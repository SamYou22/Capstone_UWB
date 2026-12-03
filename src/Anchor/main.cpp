// ─────────────────────────────────────────────────────────────────────────────
// ANCHOR firmware (PlatformIO env "anchor"): one ESP32 + one DWM3000, DS-TWR RESPONDER.
// The reports/slides call this unit the "tag"/"beacon" worn by the tracked person.
//
// Any tag radio (over-the-air ID TAG_RADIO_ID_BASE + k, see include/uwb_config.h) may
// start an exchange with a Poll addressed to ANCHOR_ID. The anchor answers THAT radio:
//
//   tag radio k                         anchor (this firmware)
//   T1  Poll     (stage 1)  ───────▶   T2
//   T4          ◀───────  Response (2)  T3      t_replyB = T3 - T2
//   T5  Final    (stage 3)  ───────▶   T6      t_roundB = T6 - T3
//               ◀───────  Report  (4)           carries t_roundB, t_replyB
//
// Timestamps are DW3000 device time units (~15.65 ps). Nothing is printed between
// receiving the Poll and sending the Response, because that would stretch t_replyB.
// ─────────────────────────────────────────────────────────────────────────────
#include <SPI.h>

#include "DWM3000.h"
#include "uwb_config.h"

// ─── Configuration ───────────────────────────────────────────────────────────
constexpr uint8_t       ANCHOR_CS_PIN           = 4;      // DWM3000 chip select (SPI: SCK 18, MISO 19, MOSI 23)
constexpr uint8_t       ANCHOR_RST_PIN          = 27;     // DWM3000 RSTn
constexpr int           ANCHOR_TX_ANTENNA_DELAY = 16350;  // DW time units; uncalibrated default
constexpr unsigned long FINAL_TIMEOUT_MS        = 100;    // give up on a session if no Final arrives
constexpr unsigned long RX_REARM_IDLE_MS        = 2000;   // no RX activity for this long -> re-arm receiver
constexpr unsigned long REINIT_IDLE_MS          = 10000;  // no completed exchange for this long -> full re-init
constexpr unsigned long STATS_PERIOD_MS         = 5000;   // period of the [STATS] line
#define VERBOSE_EXCHANGE 0                                // 1 = one line per completed exchange

// ─── Session state ───────────────────────────────────────────────────────────
enum AnchorState
{
    WAIT_POLL,   // receiver on, waiting for a Poll from any tag radio
    WAIT_FINAL,  // Response sent to session_peer, waiting for its Final
};

static AnchorState   state              = WAIT_POLL;
static int           session_peer       = -1;  // over-the-air ID of the tag radio being served
static long long     t2_poll_rx         = 0;   // T2
static long long     t3_response_tx     = 0;   // T3
static int           t_replyB           = 0;   // T3 - T2
static unsigned long final_wait_started = 0;
static unsigned long last_success_ms    = 0;   // last Report sent
static unsigned long last_rx_activity_ms = 0;  // last frame or RX error seen

// ─── Statistics (printed every STATS_PERIOD_MS) ─────────────────────────────
static uint32_t polls_from[MAX_TAG_RADIOS]   = {0};
static uint32_t reports_to[MAX_TAG_RADIOS]   = {0};
static uint32_t final_timeouts = 0, rx_errors = 0, ignored_frames = 0, tx_failures = 0, reinits = 0;

static bool isTagRadioId(int id)
{
    return id >= TAG_RADIO_ID_BASE && id < TAG_RADIO_ID_BASE + MAX_TAG_RADIOS;
}

static void rearmReceiver()
{
    DWM3000.forceTRXOff();
    DWM3000.clearSystemStatus();
    DWM3000.standardRX();
}

static void endSession()
{
    state        = WAIT_POLL;
    session_peer = -1;
}

static void printStatsIfDue()
{
    static unsigned long last_print = 0;
    unsigned long now = millis();
    if (now - last_print < STATS_PERIOD_MS) return;
    last_print = now;

    Serial.printf("[STATS] up %lus | polls", now / 1000);
    for (int i = 0; i < MAX_TAG_RADIOS; i++)
        if (polls_from[i]) Serial.printf(" %d:%lu", TAG_RADIO_ID_BASE + i, (unsigned long)polls_from[i]);
    Serial.print(" | reports");
    for (int i = 0; i < MAX_TAG_RADIOS; i++)
        if (reports_to[i]) Serial.printf(" %d:%lu", TAG_RADIO_ID_BASE + i, (unsigned long)reports_to[i]);
    Serial.printf(" | final_timeouts %lu rx_errors %lu ignored %lu tx_fail %lu reinit %lu\n",
                  (unsigned long)final_timeouts, (unsigned long)rx_errors,
                  (unsigned long)ignored_frames, (unsigned long)tx_failures, (unsigned long)reinits);
}

// Full bring-up (hard reset -> soft reset -> init() -> settings), then receiver on.
// Used at boot and for recovery: a reset alone would leave the chip unconfigured.
static bool bringUpAnchorRadio()
{
    const char *failed_step = DWM3000.bringUp(ANCHOR_ID, ANCHOR_TX_ANTENNA_DELAY, 3);
    if (failed_step)
    {
        Serial.printf("[ERROR] Radio bring-up failed at: %s\n", failed_step);
        return false;
    }
    DWM3000.standardRX();
    Serial.println("[INFO] Radio bring-up complete.");
    return true;
}

// Waits (bounded) for the frame started by ds_sendRTInfo() to leave the antenna.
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
    DWM3000.begin(ANCHOR_CS_PIN, ANCHOR_RST_PIN);   // CS high, RSTn released, SPI.begin()

    Serial.printf("> ANCHOR %d - DS-TWR responder for tag radio IDs %d..%d <\n",
                  ANCHOR_ID, TAG_RADIO_ID_BASE, TAG_RADIO_ID_BASE + MAX_TAG_RADIOS - 1);

    while (!bringUpAnchorRadio())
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
    if (state == WAIT_POLL)
    {
        if (now - last_success_ms > REINIT_IDLE_MS)
        {
            Serial.printf("[RECOVERY] No completed exchange for %lu ms; full radio re-init\n", REINIT_IDLE_MS);
            reinits++;
            if (!bringUpAnchorRadio())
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
        DWM3000.standardRX();
        return;
    }

    bool error_frame = DWM3000.ds_isErrorFrame();
    int  sender      = DWM3000.getSenderID();
    int  destination = DWM3000.getDestinationID();
    int  stage       = DWM3000.ds_getStage();

    // A Poll from any tag radio starts a new session (and abandons any session in progress).
    if (!error_frame && destination == ANCHOR_ID && stage == FRAME_POLL && isTagRadioId(sender))
    {
        // ── timing-critical: no Serial output until the Response is on air ──
        t2_poll_rx = DWM3000.readRXTimestamp();                 // T2
        DWM3000.clearSystemStatus();
        DWM3000.setDestinationID(sender);
        if (!DWM3000.ds_sendFrame(FRAME_RESPONSE))              // receiver is re-armed either way
        {
            tx_failures++;
            endSession();
            return;
        }
        t3_response_tx     = DWM3000.readTXTimestamp();         // T3
        t_replyB           = (int)(t3_response_tx - t2_poll_rx);
        session_peer       = sender;
        state              = WAIT_FINAL;
        final_wait_started = millis();
        polls_from[sender - TAG_RADIO_ID_BASE]++;
        return;
    }

    // The Final must come from the radio we answered.
    if (!error_frame && state == WAIT_FINAL && destination == ANCHOR_ID &&
        stage == FRAME_FINAL && sender == session_peer)
    {
        long long t6_final_rx = DWM3000.readRXTimestamp();     // T6
        int t_roundB = (int)(t6_final_rx - t3_response_tx);
        DWM3000.clearSystemStatus();
        DWM3000.setDestinationID(session_peer);
        DWM3000.ds_sendRTInfo(t_roundB, t_replyB);              // Report (stage 4)
        if (!waitForTxDone()) tx_failures++;
        DWM3000.clearSystemStatus();
        DWM3000.standardRX();

        reports_to[session_peer - TAG_RADIO_ID_BASE]++;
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
    Serial.printf("[RX] ignored: sender=%d dest=%d stage=%d error=%d\n", sender, destination, stage, error_frame);
#endif
    DWM3000.clearSystemStatus();
    DWM3000.standardRX();
}
