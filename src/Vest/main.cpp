// ─────────────────────────────────────────────────────────────────────────────
// VEST firmware (PlatformIO env "vest"): the operator's ESP32 driving SEVERAL DWM3000
// radios that share one SPI bus (SCK 18 / MISO 19 / MOSI 23), each with its own CS and
// RST pin (table in include/vest_radios.h). The reports/slides call this the "anchor
// unit" and each of its radios an "anchor".
//
// The radios take turns. The active radio runs one full DS-TWR exchange (initiator)
// with the beacon (responder, src/Beacon), then the next radio takes over:
//
//   vest radio k (ID VEST_RADIO_ID_BASE + k)   beacon (BEACON_ID)
//   T1  Poll     (type 1)   ───────────────▶  T2
//   T4          ◀───────────────  Response (2) T3
//   T5  Final    (type 3)   ───────────────▶  T6
//               ◀───────────────  Report   (4) [t_roundB = T6-T3, t_replyB = T3-T2]
//   t_roundA = T4 - T1, t_replyA = T5 - T4   (all four from radio k's own clock)
//
// Radios are switched ONLY between exchanges, after every exchange, success or not.
// A failing radio is re-initialised and, if it keeps failing, taken offline and
// retried periodically, so one bad radio never blocks the others.
//
// The DWM3000 driver is all-static: every DWM3000.* call goes to the radio picked by
// the last selectRadio(k).
//
// The radios' filtered distances are trilaterated into the beacon's position
// (src/Vest/trilateration.h), using the radio positions in include/vest_radios.h. The
// vest also hosts a Wi-Fi access point and broadcasts each fix to the PIP-RADAR display
// every DISPLAY_PERIOD_MS (src/Vest/display_link.h).
//
// Serial output (115200 baud): "[BRINGUP]" per radio at boot, then every OUTPUT_PERIOD_MS
// a "Distances" line (every radio) and a "Location" line (the beacon), and "[STATS]" per
// radio plus one "[WIFI]" line every STATS_PERIOD_MS; see README.
// ─────────────────────────────────────────────────────────────────────────────
#include <SPI.h>

#include "DWM3000.h"
#include "display_link.h"
#include "ranging_filter.h"
#include "trilateration.h"
#include "uwb_config.h"
#include "vest_radios.h"   // VEST_RADIOS[]: one line per DWM3000 wired to this ESP32

// ─── Timing / recovery policy ────────────────────────────────────────────────
constexpr unsigned long RESPONSE_TIMEOUT_MS    = 100;   // wait for Response, and for Report
constexpr int           REINIT_AFTER_FAILURES  = 3;     // consecutive failed exchanges -> full re-init
constexpr int           OFFLINE_AFTER_FAILURES = 9;     // consecutive failed exchanges -> offline
constexpr unsigned long OFFLINE_RETRY_MS       = 5000;  // how often an offline radio is retried
constexpr unsigned long STATS_PERIOD_MS        = 5000;  // period of the [STATS] lines
constexpr unsigned long OUTPUT_PERIOD_MS       = 250;   // period of the Distances + Location lines
constexpr unsigned long DISPLAY_PERIOD_MS      = 100;   // period of the fixes sent to the display
constexpr unsigned long RANGE_MAX_AGE_MS       = 1000;  // older distances are STALE: not shown or used
constexpr float         MIN_PLAUSIBLE_CM       = -1000;  // a result outside this range is a failed exchange
constexpr float         MAX_PLAUSIBLE_CM       = 20000;  //   (bad timestamps, not a real distance)
constexpr float         CM_TO_INCH             = 0.39370079f;
#define VERBOSE_EXCHANGE 0                              // 1 = log ignored frames

// ─── Per-radio state ─────────────────────────────────────────────────────────
struct RadioHealth
{
    bool          online               = false;
    int           consecutive_failures = 0;
    unsigned long next_bringup_ms      = 0;   // when an offline radio is retried
    uint32_t attempts = 0, successes = 0, timeouts = 0, tx_failures = 0;
    uint32_t rx_errors = 0, ignored = 0, spi_errors = 0, reinits = 0;
    uint32_t bad_results = 0;   // stale timestamp or implausible distance
    unsigned long last_success_ms = 0;   // millis() of the last completed exchange
    bool          has_succeeded   = false;
};

static RangeResult ranges[NUM_VEST_RADIOS];   // latest result + median filter, per radio
static RadioHealth health[NUM_VEST_RADIOS];   // online state and counters, per radio

// State of the exchange the active radio is running.
enum class VestState
{
    SEND_POLL,      // next: send Poll (T1)
    WAIT_RESPONSE,  // Poll sent; on Response: T4, send Final (T5)
    WAIT_REPORT,    // Final sent; on Report: compute distance
};

static VestState     state            = VestState::SEND_POLL;
static int           active           = -1;   // radio currently ranging; -1 = none online
static unsigned long state_started_at = 0;    // millis() when the current wait began

static int radioId(int k) { return VEST_RADIO_ID_BASE + k; }   // over-the-air ID of radio k

// Radio k's antenna position in the vest frame (inches; x right, y forward, z up).
static Point3 radioPosition(int k) { return { VEST_RADIOS[k].x_in, VEST_RADIOS[k].y_in, VEST_RADIOS[k].z_in }; }
static const Point3 BEACON_SIDE = { BEACON_SIDE_X, BEACON_SIDE_Y, BEACON_SIDE_Z };

// ─── Radio selection ─────────────────────────────────────────────────────────

// Points the (all-static) driver at radio k; all other radios stay deselected.
static void selectRadio(int k)
{
    for (int i = 0; i < NUM_VEST_RADIOS; i++)
        digitalWrite(VEST_RADIOS[i].cs, HIGH);
    DWM3000.chipSelectPin = VEST_RADIOS[k].cs;
    DWM3000.resetPin      = VEST_RADIOS[k].rst;
}

// Full bring-up of radio k (DWM3000Class::bringUp: hard reset -> DEV_ID -> soft reset
// -> init() -> per-radio settings). Any reset wipes the chip's configuration, so init()
// ALWAYS follows a reset. Leaves the radio idle (TRXOFF). Never blocks forever.
static bool bringUpRadio(int k, int dev_id_attempts)
{
    const VestRadioConfig &cfg = VEST_RADIOS[k];
    Serial.printf("[BRINGUP] R%d (ID %d, CS %d, RST %d)\n", k, radioId(k), cfg.cs, cfg.rst);
    selectRadio(k);

    const char *failed_step = DWM3000.bringUp(radioId(k), cfg.tx_antenna_delay, dev_id_attempts);
    if (failed_step)
    {
        Serial.printf("[BRINGUP] R%d FAILED at: %s (CS %d, RST %d)\n", k, failed_step, cfg.cs, cfg.rst);
        return false;
    }
    Serial.printf("[BRINGUP] R%d ready (TX antenna delay %d)\n", k, DWM3000.getTXAntennaDelay());
    return true;
}

static void markOffline(int k, const char *why)
{
    health[k].online          = false;
    health[k].next_bringup_ms = millis() + OFFLINE_RETRY_MS;
    Serial.printf("[OFFLINE] R%d: %s. Retrying every %lu ms.\n", k, why, OFFLINE_RETRY_MS);
}

// Parks the active radio (TX/RX off, status cleared) and hands the bus to the next
// online radio. Sets active = -1 if no radio is online.
static void advanceToNextRadio()
{
    if (active >= 0)
    {
        selectRadio(active);
        DWM3000.forceTRXOff();
        DWM3000.clearSystemStatus();
    }
    state = VestState::SEND_POLL;

    for (int step = 1; step <= NUM_VEST_RADIOS; step++)
    {
        int k = (active + step + NUM_VEST_RADIOS) % NUM_VEST_RADIOS;
        if (health[k].online)
        {
            active = k;
            selectRadio(k);
            return;
        }
    }
    active = -1;
}

// Retries offline radios whose retry time has come. Called only between exchanges.
static void serviceOfflineRadios()
{
    for (int k = 0; k < NUM_VEST_RADIOS; k++)
    {
        RadioHealth &h = health[k];
        if (h.online || (long)(millis() - h.next_bringup_ms) < 0) continue;

        if (bringUpRadio(k, 1))
        {
            h.online               = true;
            h.consecutive_failures = 0;
            Serial.printf("[ONLINE] R%d is back online\n", k);
        }
        else
        {
            h.next_bringup_ms = millis() + OFFLINE_RETRY_MS;
        }
        if (active >= 0) selectRadio(active);
    }
    if (active < 0) advanceToNextRadio();
}

// Ends the active radio's exchange as failed, applies the recovery policy, and ALWAYS
// moves on to the next radio.
static void exchangeFailed(const char *why)
{
    RadioHealth &h = health[active];
    h.consecutive_failures++;
    DWM3000.forceTRXOff();
    DWM3000.clearSystemStatus();
    Serial.printf("[FAIL] R%d: %s (consecutive %d)\n", active, why, h.consecutive_failures);

    if (h.consecutive_failures >= OFFLINE_AFTER_FAILURES)
    {
        markOffline(active, "too many consecutive failed exchanges");
    }
    else if (h.consecutive_failures % REINIT_AFTER_FAILURES == 0)
    {
        h.reinits++;
        Serial.printf("[RECOVERY] R%d: full re-init after %d failed exchanges\n", active, h.consecutive_failures);
        if (!bringUpRadio(active, 3)) markOffline(active, "re-init failed");
    }
    advanceToNextRadio();
}

// ─── Output ──────────────────────────────────────────────────────────────────

// Every radio's current distance and the beacon location computed from them.
struct LocationSnapshot
{
    const char *status[NUM_VEST_RADIOS];        // nullptr = distance usable, else OFFLINE/STALE/INVALID
    float       distance_in[NUM_VEST_RADIOS];   // median distance, inches; NAN if not usable
    int         used;                           // radios that went into the fix
    BeaconFix   fix;
};

// A radio's distance is used only if the radio is online, has a valid median, and
// completed an exchange in the last RANGE_MAX_AGE_MS.
static LocationSnapshot takeLocationSnapshot()
{
    LocationSnapshot s;
    Point3 radio_pos[NUM_VEST_RADIOS];
    float  range_in[NUM_VEST_RADIOS];
    s.used = 0;

    for (int k = 0; k < NUM_VEST_RADIOS; k++)
    {
        const RadioHealth &h = health[k];
        s.distance_in[k] = NAN;
        if (!h.online)                                                                 s.status[k] = "OFFLINE";
        else if (!h.has_succeeded || millis() - h.last_success_ms > RANGE_MAX_AGE_MS)  s.status[k] = "STALE";
        else if (ranges[k].filtered_distance <= 0)                                     s.status[k] = "INVALID";
        else
        {
            s.status[k]      = nullptr;
            s.distance_in[k] = ranges[k].filtered_distance * CM_TO_INCH;
            radio_pos[s.used] = radioPosition(k);
            range_in[s.used]  = s.distance_in[k];
            s.used++;
        }
    }
    s.fix = trilaterate(radio_pos, range_in, s.used, BEACON_SIDE);
    return s;
}

// Called only between exchanges. Every DISPLAY_PERIOD_MS the location goes to the
// display (Wi-Fi); every OUTPUT_PERIOD_MS it is also printed:
//   Distances - R0: 40.12 in | R1: 39.80 in | R2: 41.03 in
//   Location  - x (right): 6.10 in, y (forward): 32.40 in, z (up): 3.20 in (fit error 0.80 in, 3 radios)
static void outputLocationIfDue()
{
    static unsigned long last_display = 0, last_print = 0;
    const bool display_due = millis() - last_display >= DISPLAY_PERIOD_MS;
    const bool print_due   = millis() - last_print   >= OUTPUT_PERIOD_MS;
    if (!display_due && !print_due) return;

    const LocationSnapshot s = takeLocationSnapshot();

    if (display_due)
    {
        last_display = millis();
        displayLinkSend(s.fix, s.distance_in, NUM_VEST_RADIOS);
    }
    if (!print_due) return;
    last_print = millis();

    Serial.print("Distances - ");
    for (int k = 0; k < NUM_VEST_RADIOS; k++)
    {
        Serial.printf("R%d: ", k);
        if (s.status[k]) Serial.print(s.status[k]);
        else             Serial.printf("%.2f in", s.distance_in[k]);
        if (k < NUM_VEST_RADIOS - 1) Serial.print(" | ");
    }
    Serial.println();

    if (s.fix.ok)
        Serial.printf("Location  - x (right): %.2f in, y (forward): %.2f in, z (up): %.2f in (fit error %.2f in, %d radios)%s\n",
                      s.fix.x, s.fix.y, s.fix.z, s.fix.fit_error, s.used,
                      RADIO_POSITIONS_ARE_PLACEHOLDERS ? " [placeholder radio positions]" : "");
    else
        Serial.printf("Location  - unknown: %s (have %d)\n", s.fix.why_not, s.used);
}

static void printStatsIfDue()
{
    static unsigned long last_print = 0;
    if (millis() - last_print < STATS_PERIOD_MS) return;
    last_print = millis();

    for (int k = 0; k < NUM_VEST_RADIOS; k++)
    {
        const RadioHealth &h = health[k];
        float pct = h.attempts ? 100.0f * h.successes / h.attempts : 0.0f;
        Serial.printf("[STATS] R%d %s attempts %lu ok %lu (%.1f%%) timeout %lu tx_fail %lu rx_err %lu ignored %lu spi_err %lu bad_result %lu reinit %lu\n",
                      k, h.online ? "online " : "OFFLINE",
                      (unsigned long)h.attempts, (unsigned long)h.successes, pct,
                      (unsigned long)h.timeouts, (unsigned long)h.tx_failures, (unsigned long)h.rx_errors,
                      (unsigned long)h.ignored, (unsigned long)h.spi_errors, (unsigned long)h.bad_results,
                      (unsigned long)h.reinits);
    }
    displayLinkPrintStatus();
}

// ─── Arduino entry points ────────────────────────────────────────────────────

void setup()
{
    Serial.setTxBufferSize(2048);   // printing never blocks the ranging loop
    Serial.begin(115200);

    // Deselect EVERY radio before any SPI traffic: a floating CS would let two radios
    // drive MISO at once. RSTn lines are released (input), never driven high.
    for (int k = 0; k < NUM_VEST_RADIOS; k++)
    {
        pinMode(VEST_RADIOS[k].cs, OUTPUT);
        digitalWrite(VEST_RADIOS[k].cs, HIGH);
        pinMode(VEST_RADIOS[k].rst, INPUT);
    }
    SPI.begin();   // VSPI defaults: SCK 18, MISO 19, MOSI 23; 1 MHz

    Serial.printf("> VEST - %d DWM3000 radios, DS-TWR with beacon ID %d <\n", NUM_VEST_RADIOS, BEACON_ID);
    for (int k = 0; k < NUM_VEST_RADIOS; k++)
    {
        Serial.printf("  R%d: ID %d, CS %d, RST %d, position x %.2f in, y %.2f in, z %.2f in\n", k, radioId(k),
                      VEST_RADIOS[k].cs, VEST_RADIOS[k].rst, VEST_RADIOS[k].x_in, VEST_RADIOS[k].y_in,
                      VEST_RADIOS[k].z_in);
    }
    if (RADIO_POSITIONS_ARE_PLACEHOLDERS)
        Serial.println("[TRILAT] WARNING: radio positions are placeholders (include/vest_radios.h); the location is not real yet.");
    trilaterationSelfTest();
    {
        Point3 all[NUM_VEST_RADIOS];
        for (int k = 0; k < NUM_VEST_RADIOS; k++) all[k] = radioPosition(k);
        if (const char *warning = radioGeometryWarning(all, NUM_VEST_RADIOS, BEACON_SIDE))
            Serial.printf("[TRILAT] WARNING: %s (include/vest_radios.h)\n", warning);
    }

    for (int k = 0; k < NUM_VEST_RADIOS; k++)
    {
        health[k].online = bringUpRadio(k, 3);
        if (!health[k].online) markOffline(k, "bring-up failed at boot");
    }

    active = -1;
    advanceToNextRadio();
    if (active < 0) Serial.println("[ERROR] No radio came up. Retrying offline radios periodically.");
    displayLinkBegin();   // after the radios: a Wi-Fi start-up problem never delays ranging
    Serial.println("[INFO] Setup finished.");
}

void loop()
{
    printStatsIfDue();
    if (state == VestState::SEND_POLL)   // between exchanges: safe to do slow work
    {
        serviceOfflineRadios();
        outputLocationIfDue();
    }
    if (active < 0) { delay(10); return; }

    RadioHealth &h = health[active];
    RangeResult    &r = ranges[active];

    switch (state)
    {
    case VestState::SEND_POLL:
    {
        h.attempts++;
        if (!DWM3000.checkSPI())   // DEV_ID read: catches an unplugged radio or a bus fault
        {
            h.spi_errors++;
            exchangeFailed("SPI check (DEV_ID) failed");
            break;
        }
        DWM3000.forceTRXOff();
        DWM3000.clearSystemStatus();
        DWM3000.setSenderID(radioId(active));
        DWM3000.setDestinationID(BEACON_ID);
        if (!DWM3000.sendRangingFrame(FRAME_POLL))
        {
            h.tx_failures++;
            exchangeFailed("Poll TX failed");
            break;
        }
        long long prev_t5 = r.tx;
        r.tx             = DWM3000.readTXTimestamp();   // T1
        if (r.tx == prev_t5)   // TX_STAMP did not change: the radio's timestamps are stuck
        {
            h.bad_results++;
            exchangeFailed("TX timestamp did not update (stale T1)");
            break;
        }
        state            = VestState::WAIT_RESPONSE;
        state_started_at = millis();
        break;
    }

    case VestState::WAIT_RESPONSE:
    case VestState::WAIT_REPORT:
    {
        int expected_frame = (state == VestState::WAIT_RESPONSE) ? FRAME_RESPONSE : FRAME_REPORT;
        int rx = DWM3000.receivedFrameSucc();

        if (rx == 0)
        {
            if (millis() - state_started_at > RESPONSE_TIMEOUT_MS)
            {
                h.timeouts++;
                exchangeFailed(state == VestState::WAIT_RESPONSE ? "timeout waiting for Response"
                                                                 : "timeout waiting for Report");
            }
            break;
        }
        if (rx == 2)   // receive error: keep listening until the timeout
        {
            h.rx_errors++;
            DWM3000.clearSystemStatus();
            DWM3000.startRx();
            break;
        }

        bool error_frame = DWM3000.isErrorFrame();
        int  sender      = DWM3000.getSenderID();
        int  destination = DWM3000.getDestinationID();
        int  frame_type  = DWM3000.getFrameType();
        if (error_frame || sender != BEACON_ID || destination != radioId(active) || frame_type != expected_frame)
        {
            h.ignored++;
#if VERBOSE_EXCHANGE
            Serial.printf("[RX] R%d ignored: sender=%d dest=%d type=%d error=%d\n",
                          active, sender, destination, frame_type, error_frame);
#endif
            DWM3000.clearSystemStatus();
            DWM3000.startRx();
            break;
        }

        if (state == VestState::WAIT_RESPONSE)
        {
            // ── timing-critical: no Serial output between T4 and T5 ──
            long long prev_t4 = r.rx;
            r.rx = DWM3000.readRXTimestamp();             // T4
            if (r.rx == prev_t4)   // RX timestamp did not change: CIA result stuck
            {
                h.bad_results++;
                exchangeFailed("RX timestamp did not update (stale T4)");
                break;
            }
            DWM3000.clearSystemStatus();
            if (!DWM3000.sendRangingFrame(FRAME_FINAL))
            {
                h.tx_failures++;
                exchangeFailed("Final TX failed");
                break;
            }
            long long t1 = r.tx;
            r.t_roundA = r.rx - t1;                       // T4 - T1
            r.tx       = DWM3000.readTXTimestamp();       // T5
            r.t_replyA = r.tx - r.rx;                     // T5 - T4
            if (r.tx == t1)
            {
                h.bad_results++;
                exchangeFailed("TX timestamp did not update (stale T5)");
                break;
            }
            state            = VestState::WAIT_REPORT;
            state_started_at = millis();
        }
        else
        {
            r.clock_offset = DWM3000.getRawClockOffset();
            int t_roundB   = DWM3000.read(RX_BUFFER_0_REG, 0x04);   // Report bytes 4-7
            int t_replyB   = DWM3000.read(RX_BUFFER_0_REG, 0x08);   // Report bytes 8-11
            DWM3000.clearSystemStatus();

            int tof_ticks = DWM3000.computeTofTicks(r.t_roundA, r.t_replyA, t_roundB, t_replyB, r.clock_offset);
            float distance_cm = DWM3000.convertToCM(tof_ticks);
            if (distance_cm < MIN_PLAUSIBLE_CM || distance_cm > MAX_PLAUSIBLE_CM)
            {
                // Seen once after a radio glitch + re-init: every later result was garbage
                // while the exchange itself "succeeded". Count it as a failure so the
                // recovery policy (re-init, offline) acts instead of printing nonsense.
                h.bad_results++;
                exchangeFailed("implausible distance (bad timestamps)");
                break;
            }
            r.distance           = distance_cm;
            r.signal_strength    = DWM3000.getSignalStrength();
            r.fp_signal_strength = DWM3000.getFirstPathSignalStrength();
            updateFilteredDistance(r);

            h.successes++;
            h.consecutive_failures = 0;
            h.last_success_ms      = millis();
            h.has_succeeded        = true;
            advanceToNextRadio();
        }
        break;
    }
    }
}
