// ─────────────────────────────────────────────────────────────────────────────
// BEACON firmware (PlatformIO env "beacon"): one ESP32 + one DWM3000 worn by the tracked
// person; DS-TWR RESPONDER. The reports/slides call this unit the "tag" or "beacon".
//
// Any vest radio (over-the-air ID VEST_RADIO_ID_BASE + k, see include/uwb_config.h) may
// start an exchange with a Poll addressed to BEACON_ID. The beacon answers THAT radio:
//
//   vest radio k                        beacon (this firmware)
//   T1  Poll     (type 1)   ───────▶   T2
//   T4          ◀───────  Response (2)  T3      t_replyB = T3 - T2  (Db)
//   T5  Final    (type 3)   ───────▶   T6      t_roundB = T6 - T3  (Rb)
//               ◀───────  Report  (4)           carries t_roundB, t_replyB
//
// Timestamps are DW3000 device time units (~15.65 ps). Nothing is printed between
// receiving the Poll and sending the Response, because that would stretch t_replyB.
//
// Serial output (115200 baud): bring-up lines, then a "[STATS]" line every
// STATS_PERIOD_MS with per-radio Poll and Report counts; see README.
// ─────────────────────────────────────────────────────────────────────────────
#include <SPI.h>

#include "DWM3000.h"
#include "uwb_config.h"

// ─── Configuration ───────────────────────────────────────────────────────────
constexpr uint8_t       BEACON_CS_PIN           = 4;      // DWM3000 chip select (SPI: SCK 18, MISO 19, MOSI 23)
constexpr uint8_t       BEACON_RST_PIN          = 27;     // DWM3000 RSTn (pulled low to reset; never driven high)
constexpr int           BEACON_TX_ANTENNA_DELAY = 16350;  // DW time units (~15.65 ps); uncalibrated default
constexpr unsigned long FINAL_TIMEOUT_MS        = 100;    // give up on a session if no Final arrives
constexpr unsigned long RX_REARM_IDLE_MS        = 2000;   // no RX activity for this long -> re-arm receiver
constexpr unsigned long REINIT_IDLE_MS          = 10000;  // no completed exchange for this long -> full re-init
constexpr unsigned long STATS_PERIOD_MS         = 5000;   // period of the [STATS] line
#define VERBOSE_EXCHANGE 0                                // 1 = one line per completed exchange

// ─── Session state ───────────────────────────────────────────────────────────
enum class BeaconState
{
    WAIT_POLL,   // receiver on, waiting for a Poll from any vest radio
    WAIT_FINAL,  // Response sent to session_peer, waiting for its Final
};

static BeaconState   state              = BeaconState::WAIT_POLL;
static int           session_peer       = -1;  // over-the-air ID of the vest radio being served
static long long     t2_poll_rx         = 0;   // T2
static long long     t3_response_tx     = 0;   // T3
static long long     last_rx_stamp      = 0;   // previous T2 or T6, to catch a stuck RX timestamp
static int           t_replyB           = 0;   // T3 - T2
static unsigned long final_wait_started = 0;   // millis() when the Response went out
static unsigned long last_success_ms    = 0;   // last Report sent
static unsigned long last_rx_activity_ms = 0;  // last frame or RX error seen

// ─── Statistics (printed every STATS_PERIOD_MS) ─────────────────────────────
static uint32_t polls_from[MAX_VEST_RADIOS]  = {0};   // indexed by sender ID - VEST_RADIO_ID_BASE
static uint32_t reports_to[MAX_VEST_RADIOS]  = {0};
static uint32_t final_timeouts = 0, rx_errors = 0, ignored_frames = 0, tx_failures = 0, reinits = 0;
static uint32_t stale_timestamps = 0;   // RX timestamp equal to the previous one: radio needs a re-init

static bool isVestRadioId(int id)
{
    return id >= VEST_RADIO_ID_BASE && id < VEST_RADIO_ID_BASE + MAX_VEST_RADIOS;
}

static void rearmReceiver()
{
    DWM3000.forceTRXOff();
    DWM3000.clearSystemStatus();
    DWM3000.startRx();
}

static void endSession()
{
    state        = BeaconState::WAIT_POLL;
    session_peer = -1;
}

static void printStatsIfDue()
{
    static unsigned long last_print = 0;
    unsigned long now = millis();
    if (now - last_print < STATS_PERIOD_MS) return;
    last_print = now;

    Serial.printf("[STATS] up %lus | polls", now / 1000);
    for (int i = 0; i < MAX_VEST_RADIOS; i++)
        if (polls_from[i]) Serial.printf(" %d:%lu", VEST_RADIO_ID_BASE + i, (unsigned long)polls_from[i]);
    Serial.print(" | reports");
    for (int i = 0; i < MAX_VEST_RADIOS; i++)
        if (reports_to[i]) Serial.printf(" %d:%lu", VEST_RADIO_ID_BASE + i, (unsigned long)reports_to[i]);
    Serial.printf(" | final_timeouts %lu rx_errors %lu ignored %lu tx_fail %lu stale_ts %lu reinit %lu\n",
                  (unsigned long)final_timeouts, (unsigned long)rx_errors,
                  (unsigned long)ignored_frames, (unsigned long)tx_failures,
                  (unsigned long)stale_timestamps, (unsigned long)reinits);
}

// Full bring-up (hard reset -> soft reset -> init() -> settings), then receiver on.
// Used at boot and for recovery: a reset alone would leave the chip unconfigured.
static bool bringUpBeaconRadio()
{
    const char *failed_step = DWM3000.bringUp(BEACON_ID, BEACON_TX_ANTENNA_DELAY, 3);
    if (failed_step)
    {
        Serial.printf("[ERROR] Radio bring-up failed at: %s\n", failed_step);
        return false;
    }
    DWM3000.startRx();
    Serial.println("[INFO] Radio bring-up complete.");
    return true;
}

// Waits (bounded) for the frame started by sendReport() to leave the antenna.
static bool waitForTxDone()
{
    for (int i = 0; i < 200; i++)   // up to ~20 ms
    {
        if (DWM3000.sentFrameSucc()) return true;
        delayMicroseconds(100);
    }
    return false;
}

// ─── Arduino entry points ────────────────────────────────────────────────────

void setup()
{
    Serial.setTxBufferSize(2048);   // printing never blocks the ranging loop
    Serial.begin(115200);
    DWM3000.begin(BEACON_CS_PIN, BEACON_RST_PIN);   // CS high, RSTn released, SPI.begin()

    Serial.printf("> BEACON %d - DS-TWR responder for vest radio IDs %d..%d <\n",
                  BEACON_ID, VEST_RADIO_ID_BASE, VEST_RADIO_ID_BASE + MAX_VEST_RADIOS - 1);

    while (!bringUpBeaconRadio())
    {
        Serial.println("[ERROR] Radio bring-up failed; retrying in 2 s");
        delay(2000);
    }

    Serial.print("Antenna delay set to: ");
    Serial.println(DWM3000.getTXAntennaDelay());
    Serial.println("[INFO] Setup finished.");

    last_success_ms = last_rx_activity_ms = millis();
}

void loop()
{
    unsigned long now = millis();
    printStatsIfDue();

    // ── Self-recovery (only between sessions) ────────────────────────────────
    if (state == BeaconState::WAIT_POLL)
    {
        if (now - last_success_ms > REINIT_IDLE_MS)
        {
            Serial.printf("[RECOVERY] No completed exchange for %lu ms; full radio re-init\n", REINIT_IDLE_MS);
            reinits++;
            if (!bringUpBeaconRadio())
                Serial.println("[ERROR] Re-init failed; will retry");
            last_success_ms = last_rx_activity_ms = millis();
            return;
        }
        if (now - last_rx_activity_ms > RX_REARM_IDLE_MS)
        {
            rearmReceiver();
            last_rx_activity_ms = now;
        }
    }
    else if (now - final_wait_started > FINAL_TIMEOUT_MS)   // WAIT_FINAL timed out
    {
        final_timeouts++;
#if VERBOSE_EXCHANGE
        Serial.printf("[WARNING] Timeout waiting for Final from %d\n", session_peer);
#endif
        endSession();
        rearmReceiver();
    }

    // ── Receive ──────────────────────────────────────────────────────────────
    int rx = DWM3000.receivedFrameSucc();
    if (rx == 0) return;
    last_rx_activity_ms = now;

    if (rx == 2)   // receive error (bad FCS, PHR error, sync loss, ...): keep listening
    {
        rx_errors++;
        DWM3000.clearSystemStatus();
        DWM3000.startRx();
        return;
    }

    bool error_frame = DWM3000.isErrorFrame();
    int  sender      = DWM3000.getSenderID();
    int  destination = DWM3000.getDestinationID();
    int  frame_type  = DWM3000.getFrameType();

    // A Poll from any vest radio starts a new session (and abandons any session in progress).
    if (!error_frame && destination == BEACON_ID && frame_type == FRAME_POLL && isVestRadioId(sender))
    {
        // ── timing-critical: no Serial output until the Response is on air ──
        t2_poll_rx = DWM3000.readRXTimestamp();                 // T2
        if (t2_poll_rx == last_rx_stamp)   // stuck RX timestamp: drop it; no exchange
        {                                  // completes, so REINIT_IDLE_MS re-inits the radio
            stale_timestamps++;
            endSession();
            DWM3000.clearSystemStatus();
            DWM3000.startRx();
            return;
        }
        last_rx_stamp = t2_poll_rx;
        DWM3000.clearSystemStatus();
        DWM3000.setDestinationID(sender);
        if (!DWM3000.sendRangingFrame(FRAME_RESPONSE))              // receiver is re-armed either way
        {
            tx_failures++;
            endSession();
            return;
        }
        t3_response_tx     = DWM3000.readTXTimestamp();         // T3
        t_replyB           = (int)(t3_response_tx - t2_poll_rx);
        session_peer       = sender;
        state              = BeaconState::WAIT_FINAL;
        final_wait_started = millis();
        polls_from[sender - VEST_RADIO_ID_BASE]++;
        return;
    }

    // The Final must come from the radio we answered.
    if (!error_frame && state == BeaconState::WAIT_FINAL && destination == BEACON_ID &&
        frame_type == FRAME_FINAL && sender == session_peer)
    {
        long long t6_final_rx = DWM3000.readRXTimestamp();     // T6
        if (t6_final_rx == last_rx_stamp)   // stuck RX timestamp (see the T2 check)
        {
            stale_timestamps++;
            endSession();
            DWM3000.clearSystemStatus();
            DWM3000.startRx();
            return;
        }
        last_rx_stamp = t6_final_rx;
        int t_roundB = (int)(t6_final_rx - t3_response_tx);
        DWM3000.clearSystemStatus();
        DWM3000.setDestinationID(session_peer);
        DWM3000.sendReport(t_roundB, t_replyB);              // Report (type 4)
        if (!waitForTxDone()) tx_failures++;
        DWM3000.clearSystemStatus();
        DWM3000.startRx();

        reports_to[session_peer - VEST_RADIO_ID_BASE]++;
        last_success_ms = millis();
#if VERBOSE_EXCHANGE
        Serial.printf("[OK] %d: t_replyB=%d t_roundB=%d\n", session_peer, t_replyB, t_roundB);
#endif
        endSession();
        return;
    }

    // Anything else: not for us, stale Final, wrong peer, error frame. Keep listening.
    ignored_frames++;
#if VERBOSE_EXCHANGE
    Serial.printf("[RX] ignored: sender=%d dest=%d type=%d error=%d\n", sender, destination, frame_type, error_frame);
#endif
    DWM3000.clearSystemStatus();
    DWM3000.startRx();
}
