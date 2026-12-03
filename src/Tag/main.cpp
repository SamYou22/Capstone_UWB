// ─────────────────────────────────────────────────────────────────────────────
// TAG firmware (PlatformIO env "tag"): one ESP32 driving SEVERAL DWM3000 radios that
// share one SPI bus (SCK 18 / MISO 19 / MOSI 23), each with its own CS and RST pin.
// The reports/slides call this the "anchor unit" on the operator's vest.
//
// The radios take turns. The active radio runs one full DS-TWR exchange (initiator)
// with the single anchor (responder, src/Anchor), then the next radio takes over:
//
//   radio k (ID TAG_RADIO_ID_BASE + k)        anchor (ANCHOR_ID)
//   T1  Poll     (stage 1)  ───────────────▶  T2
//   T4          ◀───────────────  Response (2) T3
//   T5  Final    (stage 3)  ───────────────▶  T6
//               ◀───────────────  Report   (4) [t_roundB = T6-T3, t_replyB = T3-T2]
//   t_roundA = T4 - T1, t_replyA = T5 - T4   (all four from radio k's own clock)
//
// Radios are switched ONLY between exchanges, after every exchange, success or not.
// A failing radio is re-initialised and, if it keeps failing, taken offline and
// retried periodically, so one bad radio never blocks the others.
//
// The DWM3000 driver is all-static: every DWM3000.* call goes to the radio picked by
// the last selectRadio(k).
// ─────────────────────────────────────────────────────────────────────────────
#include <SPI.h>

#include "tag.h"
#include "uwb_config.h"

// ─── Radio table: ONE LINE PER DWM3000 WIRED TO THIS ESP32 ───────────────────
struct TagRadioConfig
{
    uint8_t cs;                // chip-select GPIO (active low; idles high)
    uint8_t rst;               // RSTn GPIO (pulled low to reset, then released; never driven high)
    int     tx_antenna_delay;  // DW time units (~15.65 ps); 16350 = uncalibrated default
};

static const TagRadioConfig TAG_RADIO_CONFIG[] = {
    { 4, 27, 16350 },   // radio 0 -> over-the-air ID 10
    { 5, 26, 16350 },   // radio 1 -> over-the-air ID 11
};
constexpr int NUM_LOCAL_RADIOS = sizeof(TAG_RADIO_CONFIG) / sizeof(TAG_RADIO_CONFIG[0]);
static_assert(NUM_LOCAL_RADIOS <= MAX_TAG_RADIOS, "anchor only answers MAX_TAG_RADIOS tag IDs");

// ─── Timing / recovery policy ────────────────────────────────────────────────
constexpr unsigned long RESPONSE_TIMEOUT_MS    = 100;   // wait for Response, and for Report
constexpr int           REINIT_AFTER_FAILURES  = 3;     // consecutive failed exchanges -> full re-init
constexpr int           OFFLINE_AFTER_FAILURES = 9;     // consecutive failed exchanges -> offline
constexpr unsigned long OFFLINE_RETRY_MS       = 5000;  // how often an offline radio is retried
constexpr unsigned long STATS_PERIOD_MS        = 5000;  // period of the [STATS] lines
constexpr float         CM_TO_INCH             = 0.39370079f;
#define VERBOSE_EXCHANGE 0                              // 1 = log ignored frames

// ─── Per-radio state ─────────────────────────────────────────────────────────
struct TagRadioHealth
{
    bool          online               = false;
    int           consecutive_failures = 0;
    unsigned long next_bringup_ms      = 0;   // when an offline radio is retried
    uint32_t attempts = 0, successes = 0, timeouts = 0, tx_failures = 0;
    uint32_t rx_errors = 0, ignored = 0, spi_errors = 0, reinits = 0;
};

AnchorData            tagRadios[NUM_LOCAL_RADIOS];      // ranging data per radio (timestamps, filter)
static TagRadioHealth radioHealth[NUM_LOCAL_RADIOS];

enum ExchangeStage
{
    SEND_POLL,      // next: send Poll (T1)
    WAIT_RESPONSE,  // Poll sent; on Response: T4, send Final (T5)
    WAIT_REPORT,    // Final sent; on Report: compute distance
};

static ExchangeStage stage            = SEND_POLL;
static int           active           = -1;   // radio currently ranging; -1 = none online
static unsigned long stage_started_at = 0;

static int radioId(int k) { return TAG_RADIO_ID_BASE + k; }

// ─── Radio selection ─────────────────────────────────────────────────────────

// Points the (all-static) driver at radio k; all other radios stay deselected.
static void selectRadio(int k)
{
    for (int i = 0; i < NUM_LOCAL_RADIOS; i++)
        digitalWrite(TAG_RADIO_CONFIG[i].cs, HIGH);
    DWM3000.chipSelectPin = TAG_RADIO_CONFIG[k].cs;
    DWM3000.resetPin      = TAG_RADIO_CONFIG[k].rst;
}

static bool waitForIdle()
{
    for (int i = 0; i < 20; i++)   // up to ~1 s
    {
        if (DWM3000.checkForIDLE()) return true;
        delay(50);
    }
    return false;
}

static bool bringUpFailed(int k, const char *step)
{
    Serial.printf("[BRINGUP] R%d FAILED at: %s (CS %d, RST %d)\n",
                  k, step, TAG_RADIO_CONFIG[k].cs, TAG_RADIO_CONFIG[k].rst);
    return false;
}

// Full bring-up of radio k, in the order proven by the 1:1 setup:
// hard reset -> DEV_ID -> IDLE -> soft reset -> IDLE -> init() -> per-radio settings.
// Any reset wipes the chip's configuration, so init() ALWAYS follows a reset.
// Leaves the radio idle (TRXOFF). Never blocks forever.
static bool bringUpRadio(int k, int spi_attempts)
{
    const TagRadioConfig &cfg = TAG_RADIO_CONFIG[k];
    Serial.printf("[BRINGUP] R%d (ID %d, CS %d, RST %d)\n", k, radioId(k), cfg.cs, cfg.rst);
    selectRadio(k);

    bool dev_id_ok = false;
    for (int attempt = 1; attempt <= spi_attempts && !dev_id_ok; attempt++)
    {
        DWM3000.hardReset();   // RSTn low 10 ms, release, wait 200 ms
        uint32_t dev_id = DWM3000.read(GEN_CFG_AES_LOW_REG, NO_OFFSET);
        dev_id_ok = (dev_id == 0xDECA0302 || dev_id == 0xDECA0312);
        Serial.printf("[BRINGUP] R%d DEV_ID 0x%08lX %s (attempt %d/%d)\n",
                      k, (unsigned long)dev_id, dev_id_ok ? "OK" : "WRONG", attempt, spi_attempts);
    }
    if (!dev_id_ok)            return bringUpFailed(k, "DEV_ID (wiring, CS, power?)");
    if (!waitForIdle())        return bringUpFailed(k, "IDLE after hard reset");

    DWM3000.softReset();
    delay(200);
    if (!waitForIdle())        return bringUpFailed(k, "IDLE after soft reset");
    if (!DWM3000.init())       return bringUpFailed(k, "init() (IDLE / PLL lock / PGF calibration)");

    DWM3000.setupGPIO();
    DWM3000.setTXAntennaDelay(cfg.tx_antenna_delay);
    DWM3000.setSenderID(radioId(k));
    DWM3000.configureAsTX();
    DWM3000.clearSystemStatus();
    DWM3000.forceTRXOff();     // park it until its turn

    Serial.printf("[BRINGUP] R%d ready (TX antenna delay %d)\n", k, DWM3000.getTXAntennaDelay());
    return true;
}

static void markOffline(int k, const char *why)
{
    radioHealth[k].online          = false;
    radioHealth[k].next_bringup_ms = millis() + OFFLINE_RETRY_MS;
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
    stage = SEND_POLL;

    for (int step = 1; step <= NUM_LOCAL_RADIOS; step++)
    {
        int k = (active + step + NUM_LOCAL_RADIOS) % NUM_LOCAL_RADIOS;
        if (radioHealth[k].online)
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
    for (int k = 0; k < NUM_LOCAL_RADIOS; k++)
    {
        TagRadioHealth &h = radioHealth[k];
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
    TagRadioHealth &h = radioHealth[active];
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

// "Distances - R0: 40.12 in | R1: 39.80 in  (R0 raw 40.31 in)" — filtered (median) values,
// plus the raw value just measured by radio `just_measured`.
static void printAllDistances(int just_measured)
{
    Serial.print("Distances - ");
    for (int k = 0; k < NUM_LOCAL_RADIOS; k++)
    {
        Serial.printf("R%d: ", k);
        if (!radioHealth[k].online)                Serial.print("OFFLINE");
        else if (tagRadios[k].filtered_distance > 0) Serial.printf("%.2f in", tagRadios[k].filtered_distance * CM_TO_INCH);
        else                                       Serial.print("INVALID");
        if (k < NUM_LOCAL_RADIOS - 1) Serial.print(" | ");
    }
    Serial.printf("  (R%d raw %.2f in)\n", just_measured, tagRadios[just_measured].distance * CM_TO_INCH);
}

static void printStatsIfDue()
{
    static unsigned long last_print = 0;
    if (millis() - last_print < STATS_PERIOD_MS) return;
    last_print = millis();

    for (int k = 0; k < NUM_LOCAL_RADIOS; k++)
    {
        const TagRadioHealth &h = radioHealth[k];
        float pct = h.attempts ? 100.0f * h.successes / h.attempts : 0.0f;
        Serial.printf("[STATS] R%d %s attempts %lu ok %lu (%.1f%%) timeout %lu tx_fail %lu rx_err %lu ignored %lu spi_err %lu reinit %lu\n",
                      k, h.online ? "online " : "OFFLINE",
                      (unsigned long)h.attempts, (unsigned long)h.successes, pct,
                      (unsigned long)h.timeouts, (unsigned long)h.tx_failures, (unsigned long)h.rx_errors,
                      (unsigned long)h.ignored, (unsigned long)h.spi_errors, (unsigned long)h.reinits);
    }
}

// ─── Arduino entry points ────────────────────────────────────────────────────

void setup()
{
    Serial.setTxBufferSize(2048);   // printing never blocks the ranging loop
    Serial.begin(115200);

    // Deselect EVERY radio before any SPI traffic: a floating CS would let two radios
    // drive MISO at once. RSTn lines are released (input), never driven high.
    for (int k = 0; k < NUM_LOCAL_RADIOS; k++)
    {
        pinMode(TAG_RADIO_CONFIG[k].cs, OUTPUT);
        digitalWrite(TAG_RADIO_CONFIG[k].cs, HIGH);
        pinMode(TAG_RADIO_CONFIG[k].rst, INPUT);
    }
    SPI.begin();   // VSPI defaults: SCK 18, MISO 19, MOSI 23; 1 MHz

    Serial.printf("> TAG - %d local DWM3000 radios, DS-TWR with anchor ID %d <\n", NUM_LOCAL_RADIOS, ANCHOR_ID);
    for (int k = 0; k < NUM_LOCAL_RADIOS; k++)
    {
        tagRadios[k].anchor_id = ANCHOR_ID;
        tagRadios[k].cs        = TAG_RADIO_CONFIG[k].cs;
        tagRadios[k].reset_pin = TAG_RADIO_CONFIG[k].rst;
        Serial.printf("  R%d: ID %d, CS %d, RST %d\n", k, radioId(k), TAG_RADIO_CONFIG[k].cs, TAG_RADIO_CONFIG[k].rst);
    }

    for (int k = 0; k < NUM_LOCAL_RADIOS; k++)
    {
        radioHealth[k].online = bringUpRadio(k, 3);
        if (!radioHealth[k].online) markOffline(k, "bring-up failed at boot");
    }

    active = -1;
    advanceToNextRadio();
    if (active < 0) Serial.println("[ERROR] No radio came up. Retrying offline radios periodically.");
    Serial.println("[INFO] Setup finished.");
}

void loop()
{
    printStatsIfDue();
    if (stage == SEND_POLL) serviceOfflineRadios();
    if (active < 0) { delay(10); return; }

    TagRadioHealth &h = radioHealth[active];
    AnchorData     &r = tagRadios[active];

    switch (stage)
    {
    case SEND_POLL:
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
        DWM3000.setDestinationID(ANCHOR_ID);
        if (!DWM3000.ds_sendFrame(FRAME_POLL))
        {
            h.tx_failures++;
            exchangeFailed("Poll TX failed");
            break;
        }
        r.tx             = DWM3000.readTXTimestamp();   // T1
        stage            = WAIT_RESPONSE;
        stage_started_at = millis();
        break;
    }

    case WAIT_RESPONSE:
    case WAIT_REPORT:
    {
        int expected_frame = (stage == WAIT_RESPONSE) ? FRAME_RESPONSE : FRAME_REPORT;
        int rx = DWM3000.receivedFrameSucc();

        if (rx == 0)
        {
            if (millis() - stage_started_at > RESPONSE_TIMEOUT_MS)
            {
                h.timeouts++;
                exchangeFailed(stage == WAIT_RESPONSE ? "timeout waiting for Response"
                                                      : "timeout waiting for Report");
            }
            break;
        }
        if (rx == 2)   // receive error: keep listening until the timeout
        {
            h.rx_errors++;
            DWM3000.clearSystemStatus();
            DWM3000.standardRX();
            break;
        }

        bool error_frame = DWM3000.ds_isErrorFrame();
        int  sender      = DWM3000.getSenderID();
        int  destination = DWM3000.getDestinationID();
        int  frame_stage = DWM3000.ds_getStage();
        if (error_frame || sender != ANCHOR_ID || destination != radioId(active) || frame_stage != expected_frame)
        {
            h.ignored++;
#if VERBOSE_EXCHANGE
            Serial.printf("[RX] R%d ignored: sender=%d dest=%d stage=%d error=%d\n",
                          active, sender, destination, frame_stage, error_frame);
#endif
            DWM3000.clearSystemStatus();
            DWM3000.standardRX();
            break;
        }

        if (stage == WAIT_RESPONSE)
        {
            // ── timing-critical: no Serial output between T4 and T5 ──
            r.rx = DWM3000.readRXTimestamp();             // T4
            DWM3000.clearSystemStatus();
            if (!DWM3000.ds_sendFrame(FRAME_FINAL))
            {
                h.tx_failures++;
                exchangeFailed("Final TX failed");
                break;
            }
            r.t_roundA = r.rx - r.tx;                     // T4 - T1
            r.tx       = DWM3000.readTXTimestamp();       // T5
            r.t_replyA = r.tx - r.rx;                     // T5 - T4
            stage            = WAIT_REPORT;
            stage_started_at = millis();
        }
        else
        {
            r.clock_offset = DWM3000.getRawClockOffset();
            int t_roundB   = DWM3000.read(RX_BUFFER_0_REG, 0x04);   // Report bytes 4-7
            int t_replyB   = DWM3000.read(RX_BUFFER_0_REG, 0x08);   // Report bytes 8-11
            DWM3000.clearSystemStatus();

            int tof_ticks = DWM3000.ds_processRTInfo(r.t_roundA, r.t_replyA, t_roundB, t_replyB, r.clock_offset);
            r.distance           = DWM3000.convertToCM(tof_ticks);
            r.signal_strength    = DWM3000.getSignalStrength();
            r.fp_signal_strength = DWM3000.getFirstPathSignalStrength();
            updateFilteredDistance(r);

            h.successes++;
            h.consecutive_failures = 0;
            printAllDistances(active);
            advanceToNextRadio();
        }
        break;
    }
    }
}
