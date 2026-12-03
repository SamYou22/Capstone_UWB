// ─────────────────────────────────────────────────────────────────────────────
// TAG SPI-bus self-test (PlatformIO env "tag_bustest"). Runs on the tag ESP32 with
// the same radio table as src/Tag/main.cpp. Sends NO ranging traffic; it only
// checks that every DWM3000 on the shared SPI bus answers correctly:
//   A. alternating DEV_ID reads (expect 0xDECA0302 every time)
//   B. per-radio register echo: write a different TX_ANTD value to each radio,
//      then read both back alternately (catches cross-talk / MISO contention)
//   C. A+B repeated at 250 kHz, 1 MHz (firmware default) and 4 MHz SPI clocks
//   D. reset isolation: hard-resetting one radio must not wipe the other
//   E. soft-reset check: does softReset() discard the configuration?
//   F. RX listen: each radio alone in RX for 3 s, counting good frames and errors
// Then repeats A+B every 5 s so wiring can be wiggled while watching the log.
// ─────────────────────────────────────────────────────────────────────────────
#include <SPI.h>

#include "../Tag/tag.h"

struct BusTestRadio { uint8_t cs, rst; };
static const BusTestRadio RADIOS[] = {
    { 4, 27 },   // radio 0
    { 5, 26 },   // radio 1
};
constexpr int N = sizeof(RADIOS) / sizeof(RADIOS[0]);
static const uint16_t ECHO_PATTERN[] = { 0x1234, 0x5678, 0x2BCD, 0x4321 };

static void sel(int k)
{
    for (int i = 0; i < N; i++) digitalWrite(RADIOS[i].cs, HIGH);
    DWM3000.chipSelectPin = RADIOS[k].cs;
    DWM3000.resetPin      = RADIOS[k].rst;
}

static bool devIdOk(uint32_t v) { return v == 0xDECA0302 || v == 0xDECA0312; }

static bool waitIdle()
{
    for (int i = 0; i < 20; i++) { if (DWM3000.checkForIDLE()) return true; delay(50); }
    return false;
}

static bool bringUp(int k)
{
    sel(k);
    DWM3000.hardReset();
    uint32_t id = DWM3000.read(0x00, 0x00);
    if (!devIdOk(id)) { Serial.printf("  R%d bring-up: DEV_ID 0x%08lX WRONG\n", k, (unsigned long)id); return false; }
    if (!waitIdle()) { Serial.printf("  R%d bring-up: no IDLE\n", k); return false; }
    DWM3000.softReset();
    delay(200);
    if (!waitIdle()) { Serial.printf("  R%d bring-up: no IDLE after soft reset\n", k); return false; }
    bool ok = DWM3000.init();
    DWM3000.setupGPIO();
    DWM3000.setTXAntennaDelay(16350);
    DWM3000.configureAsTX();
    DWM3000.clearSystemStatus();
    DWM3000.forceTRXOff();
    Serial.printf("  R%d bring-up: %s\n", k, ok ? "OK" : "init() FAILED");
    return ok;
}

static void testDevId(const char *label, int rounds)
{
    int bad[N] = {0};
    uint32_t first_bad[N] = {0};
    for (int i = 0; i < rounds; i++)
        for (int k = 0; k < N; k++)
        {
            sel(k);
            uint32_t v = DWM3000.read(0x00, 0x00);
            if (!devIdOk(v)) { if (!bad[k]) first_bad[k] = v; bad[k]++; }
        }
    for (int k = 0; k < N; k++)
    {
        Serial.printf("[A] %-8s R%d DEV_ID bad %d/%d", label, k, bad[k], rounds);
        if (bad[k]) Serial.printf(" (first bad 0x%08lX)", (unsigned long)first_bad[k]);
        Serial.println();
    }
}

static void testEcho(const char *label, int rounds)
{
    for (int k = 0; k < N; k++) { sel(k); DWM3000.write(0x01, 0x04, ECHO_PATTERN[k], 2); }
    int bad[N] = {0};
    uint32_t first_bad[N] = {0};
    for (int i = 0; i < rounds; i++)
        for (int k = 0; k < N; k++)
        {
            sel(k);
            uint32_t v = DWM3000.read(0x01, 0x04) & 0xFFFF;
            if (v != ECHO_PATTERN[k]) { if (!bad[k]) first_bad[k] = v; bad[k]++; }
        }
    for (int k = 0; k < N; k++)
    {
        Serial.printf("[B] %-8s R%d TX_ANTD echo bad %d/%d (expect 0x%04X)", label, k, bad[k], rounds, ECHO_PATTERN[k]);
        if (bad[k]) Serial.printf(" first bad 0x%04lX", (unsigned long)first_bad[k]);
        Serial.println();
    }
}

static void testResetIsolation()
{
    for (int k = 0; k < N; k++)
        for (int other = 0; other < N; other++)
        {
            if (other == k) continue;
            sel(k);
            DWM3000.write(0x01, 0x04, ECHO_PATTERN[k], 2);
            sel(other);
            DWM3000.hardReset();
            sel(k);
            uint32_t v = DWM3000.read(0x01, 0x04) & 0xFFFF;
            Serial.printf("[D] hard reset of R%d -> R%d TX_ANTD 0x%04lX (%s)\n", other, k, (unsigned long)v,
                          v == ECHO_PATTERN[k] ? "survived: RST lines are separate"
                                               : "WIPED: RST lines shared or crossed?");
        }
}

static void testSoftReset()
{
    sel(0);
    uint32_t before_chan = DWM3000.read(0x01, 0x14);
    uint32_t before_antd = DWM3000.read(0x01, 0x04) & 0xFFFF;
    DWM3000.softReset();
    delay(200);
    uint32_t after_chan = DWM3000.read(0x01, 0x14);
    uint32_t after_antd = DWM3000.read(0x01, 0x04) & 0xFFFF;
    Serial.printf("[E] R0 CHAN_CTRL 0x%08lX -> 0x%08lX, TX_ANTD 0x%04lX -> 0x%04lX after softReset() (%s)\n",
                  (unsigned long)before_chan, (unsigned long)after_chan,
                  (unsigned long)before_antd, (unsigned long)after_antd,
                  (before_chan != after_chan || before_antd != after_antd) ? "config LOST: init() needed after reset"
                                                                           : "config kept");
}

static void testRxListen(int k, unsigned long ms)
{
    for (int i = 0; i < N; i++) { sel(i); DWM3000.forceTRXOff(); DWM3000.clearSystemStatus(); }
    sel(k);
    DWM3000.standardRX();
    uint32_t good = 0, errors = 0, err_bits_or = 0;
    int samples = 0;
    char first_frames[200] = "";
    unsigned long start = millis();
    while (millis() - start < ms)
    {
        uint32_t st = DWM3000.read(0x00, 0x44);
        if (st & SYS_STATUS_FRAME_RX_GOOD)
        {
            good++;
            if (samples < 4)
            {
                // RX_FINFO (0x00:0x4C) bits 0-9 = frame length incl. 2-byte FCS
                uint32_t len = DWM3000.read(0x00, 0x4C) & 0x3FF;
                uint32_t b0  = DWM3000.read(0x12, 0x00);
                char buf[40];
                snprintf(buf, sizeof buf, " [len %lu: %02lX %02lX %02lX %02lX]", (unsigned long)len,
                         (unsigned long)(b0 & 0xFF), (unsigned long)((b0 >> 8) & 0xFF),
                         (unsigned long)((b0 >> 16) & 0xFF), (unsigned long)(b0 >> 24));
                strncat(first_frames, buf, sizeof first_frames - strlen(first_frames) - 1);
                samples++;
            }
            DWM3000.clearSystemStatus();
            DWM3000.standardRX();
        }
        else if (st & SYS_STATUS_RX_ERR)
        {
            errors++;
            err_bits_or |= (st & SYS_STATUS_RX_ERR);
            DWM3000.clearSystemStatus();
            DWM3000.standardRX();
        }
    }
    DWM3000.forceTRXOff();
    Serial.printf("[F] R%d alone in RX for %lu ms: good frames %lu, RX errors %lu (error bits seen 0x%08lX)%s%s\n",
                  k, ms, (unsigned long)good, (unsigned long)errors, (unsigned long)err_bits_or,
                  samples ? " first frames (length, bytes 0-3):" : "", first_frames);
}

// G. Radio-to-radio loopback on the tag itself: radio `tx` sends a test frame
// (sender 0xA0+tx, dest 0xB0+rx, stage 5) while radio `rx` listens. Needs no anchor.
static void testLoopback(int tx, int rx, int frames)
{
    int tx_ok = 0, good = 0, wrong = 0, errors = 0, nothing = 0;
    for (int i = 0; i < frames; i++)
    {
        sel(rx);
        DWM3000.forceTRXOff();
        DWM3000.clearSystemStatus();
        DWM3000.standardRX();

        sel(tx);
        DWM3000.forceTRXOff();
        DWM3000.clearSystemStatus();
        DWM3000.setSenderID(0xA0 + tx);
        DWM3000.setDestinationID(0xB0 + rx);
        if (DWM3000.ds_sendFrame(5)) tx_ok++;
        DWM3000.forceTRXOff();
        delay(2);

        sel(rx);
        int st = DWM3000.receivedFrameSucc();
        if (st == 1)
        {
            if (DWM3000.getSenderID() == 0xA0 + tx && DWM3000.getDestinationID() == 0xB0 + rx &&
                DWM3000.ds_getStage() == 5) good++;
            else wrong++;
        }
        else if (st == 2) errors++;
        else nothing++;
        DWM3000.forceTRXOff();
        delay(5);
    }
    Serial.printf("[G] R%d -> R%d loopback: TX done %d/%d, received OK %d, other frame %d, RX error %d, nothing %d\n",
                  tx, rx, tx_ok, frames, good, wrong, errors, nothing);
}

// H. Dump the RF configuration registers that must match on every radio.
static void dumpConfig(int k, const char *when)
{
    sel(k);
    Serial.printf("[H] R%d %-10s SYS_CFG %08lX TX_FCTRL %08lX CHAN_CTRL %08lX TX_ANTD %04lX TX_POWER %08lX "
                  "DTUNE0 %08lX DTUNE3 %08lX RF_TX_CTRL2 %08lX PLL_CFG %08lX SYS_STATUS %08lX\n",
                  k, when,
                  (unsigned long)DWM3000.read(0x00, 0x10), (unsigned long)DWM3000.read(0x00, 0x24),
                  (unsigned long)DWM3000.read(0x01, 0x14), (unsigned long)(DWM3000.read(0x01, 0x04) & 0xFFFF),
                  (unsigned long)DWM3000.read(0x01, 0x0C), (unsigned long)DWM3000.read(0x06, 0x00),
                  (unsigned long)DWM3000.read(0x06, 0x0C), (unsigned long)DWM3000.read(0x07, 0x1C),
                  (unsigned long)DWM3000.read(0x09, 0x00), (unsigned long)DWM3000.read(0x00, 0x44));
}

// I. DEV_ID reads of radio k WHILE ITS OWN RECEIVER IS ON (draws RF current).
// Clean when idle but bad here => power/ground problem on that radio, not the bus.
static void testDevIdWhileRx(int k, uint32_t hz, int rounds)
{
    SPI.setFrequency(hz);
    for (int i = 0; i < N; i++) { sel(i); DWM3000.forceTRXOff(); DWM3000.clearSystemStatus(); }
    sel(k);
    DWM3000.standardRX();
    int bad = 0;
    uint32_t first_bad = 0;
    for (int i = 0; i < rounds; i++)
    {
        uint32_t v = DWM3000.read(0x00, 0x00);
        if (!devIdOk(v)) { if (!bad) first_bad = v; bad++; }
        if ((i & 63) == 0) { DWM3000.clearSystemStatus(); DWM3000.standardRX(); }   // keep RX on
    }
    DWM3000.forceTRXOff();
    SPI.setFrequency(1000000);
    Serial.printf("[I] R%d in RX, SPI %lu Hz: DEV_ID bad %d/%d", k, (unsigned long)hz, bad, rounds);
    if (bad) Serial.printf(" (first bad 0x%08lX)", (unsigned long)first_bad);
    Serial.println();
}

static void runAB(const char *label, uint32_t hz, int rounds)
{
    SPI.setFrequency(hz);
    testDevId(label, rounds);
    testEcho(label, rounds);
    SPI.setFrequency(1000000);
}

void setup()
{
    Serial.setTxBufferSize(2048);
    Serial.begin(115200);
    for (int k = 0; k < N; k++)
    {
        pinMode(RADIOS[k].cs, OUTPUT);
        digitalWrite(RADIOS[k].cs, HIGH);
        pinMode(RADIOS[k].rst, INPUT);
    }
    SPI.begin();
    delay(100);
    Serial.println("\n> TAG SPI BUS TEST <");
    for (int k = 0; k < N; k++) Serial.printf("  R%d: CS %d, RST %d\n", k, RADIOS[k].cs, RADIOS[k].rst);

    for (int k = 0; k < N; k++) bringUp(k);
    for (int k = 0; k < N; k++) dumpConfig(k, "after init");
    // Same radio, re-initialised a second time: is the result repeatable?
    bringUp(0);
    dumpConfig(0, "re-init");
    for (int k = 0; k < N; k++) dumpConfig(k, "re-read");

    runAB("250kHz", 250000, 500);
    runAB("1MHz", 1000000, 1000);
    runAB("4MHz", 4000000, 1000);

    testResetIsolation();
    for (int k = 0; k < N; k++) bringUp(k);
    testSoftReset();
    bringUp(0);

    for (int k = 0; k < N; k++) testDevIdWhileRx(k, 1000000, 2000);
    for (int k = 0; k < N; k++) testDevIdWhileRx(k, 250000, 1000);
    for (int k = 0; k < N; k++) testRxListen(k, 3000);
    for (int tx = 0; tx < N; tx++)
        for (int rx = 0; rx < N; rx++)
            if (tx != rx) testLoopback(tx, rx, 50);
    Serial.println("[INFO] Bus test finished; repeating F (RX listen) every 5 s.");
}

void loop()
{
    delay(2000);
    for (int k = 0; k < N; k++) testDevIdWhileRx(k, 1000000, 2000);
    for (int k = 0; k < N; k++) testRxListen(k, 2000);
}
