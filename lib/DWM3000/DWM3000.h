#pragma once
// ─────────────────────────────────────────────────────────────────────────────
// DWM3000.h — register-level driver for the Qorvo DWM3000 (DW3110) UWB transceiver,
// shared by every firmware in this repo (vest, beacon, vest_bustest).
//
// Derived from the CircuitDigest ESP32-DWM3000 driver. The ESP32 talks to the chip over
// SPI (VSPI: SCK 18, MISO 19, MOSI 23) at the Arduino default 1 MHz, which is below the
// 7 MHz limit for reset and init. One static instance, DWM3000, drives whichever radio
// is selected through chipSelectPin / resetPin (see the class comment).
//
// Fixed radio settings (must match on both ends): channel 5, preamble 128, preamble
// code 9, PAC 8, 6.8 Mb/s, no STS. Status is polled; the IRQ pin is not used.
// ─────────────────────────────────────────────────────────────────────────────

#include <Arduino.h>

// ─── UWB Constants ───────────────────────────────────────────────────────────
#define LEN_RX_CAL_CONF        4
#define LEN_TX_FCTRL_CONF      6
#define LEN_AON_DIG_CFG_CONF   3
#define PMSC_STATE_IDLE        0x3
#define FCS_LEN                2
#define STDRD_SYS_CONFIG       0x188
#define DTUNE0_CONFIG          0x0F
#define SYS_STATUS_FRAME_RX_SUCC 0x2000      // RXFR: a frame is in the RX buffer (FCS may be bad!)
#define SYS_STATUS_FRAME_RX_GOOD 0x4000      // RXFCG: frame received AND its FCS (CRC) is good
#define SYS_STATUS_RX_ERR        0x4279000   // RXPHE|RXFCE|RXFSL|RXFTO|CIAERR|RXPTO|RXSTO
#define SYS_STATUS_FRAME_TX_SUCC 0x80

// Preamble lengths
#define PREAMBLE_32    4
#define PREAMBLE_64    8
#define PREAMBLE_128   5
#define PREAMBLE_256   9
#define PREAMBLE_512   11
#define PREAMBLE_1024  2
#define PREAMBLE_2048  10
#define PREAMBLE_4096  3
#define PREAMBLE_1536  6

// Channels
#define CHANNEL_5  0x0
#define CHANNEL_9  0x1

// PAC sizes
#define PAC4   0x03
#define PAC8   0x00
#define PAC16  0x01
#define PAC32  0x02

// Datarates
#define DATARATE_6_8MB  0x1
#define DATARATE_850KB  0x0

// PHR
#define PHR_MODE_STANDARD  0x0
#define PHR_MODE_LONG      0x1
#define PHR_RATE_6_8MB     0x1
#define PHR_RATE_850KB     0x0

// Masks
#define SPIRDY_MASK         0x80
#define RCINIT_MASK         0x100
#define BIAS_CTRL_BIAS_MASK 0x1F

// Register base addresses
#define GEN_CFG_AES_LOW_REG  0x00
#define GEN_CFG_AES_HIGH_REG 0x01
#define STS_CFG_REG          0x2
#define RX_TUNE_REG          0x3
#define EXT_SYNC_REG         0x4
#define GPIO_CTRL_REG        0x5
#define DRX_REG              0x6
#define RF_CONF_REG          0x7
#define RF_CAL_REG           0x8
#define FS_CTRL_REG          0x9
#define AON_REG              0xA
#define OTP_IF_REG           0xB
#define CIA_REG1             0xC
#define CIA_REG2             0xD
#define CIA_REG3             0xE
#define DIG_DIAG_REG         0xF
#define PMSC_REG             0x11
#define RX_BUFFER_0_REG      0x12
#define RX_BUFFER_1_REG      0x13
#define TX_BUFFER_REG        0x14
#define ACC_MEM_REG          0x15
#define SCRATCH_RAM_REG      0x16
#define AES_RAM_REG          0x17
#define SET_1_2_REG          0x18
#define INDIRECT_PTR_A_REG   0x1D
#define INDIRECT_PTR_B_REG   0x1E
#define IN_PTR_CFG_REG       0x1F

// Timing / physics
#define PS_UNIT        15.6500400641025641    // ps per DW3000 device time unit (1 / (128 x 499.2 MHz))
#define SPEED_OF_LIGHT 0.029979245800         // cm per ps
#define CLOCK_OFFSET_CHAN_5_CONSTANT -0.5731e-3f
#define CLOCK_OFFSET_CHAN_9_CONSTANT -0.1252e-3f
#define NO_OFFSET 0x0
#define DEBUG_OUTPUT  0                        // 1 = print every SPI transaction (very slow)

// ─── DWM3000 Class ────────────────────────────────────────────────────────────
//
// PRECONDITIONS for every call:
//   * The driver is all-static and talks to ONE radio at a time: the one whose chip
//     select is chipSelectPin (and reset line resetPin). Multi-radio firmware switches
//     radios by assigning those two pins, and only BETWEEN ranging exchanges.
//   * Any hardReset() or softReset() returns the chip to its register defaults. Call
//     bringUp() (or init() plus the per-radio settings) again after every reset.
//   * Units: timestamps and intervals are DW3000 device time units (~15.65 ps each,
//     PS_UNIT); distances are cm; antenna delays are device time units.
//
// Register addresses are written (base, sub-address) as in the DW3000 User Manual,
// e.g. SYS_STATUS = (0x00, 0x44).

class DWM3000Class
{
public:
    // ── Chip setup ───────────────────────────────────────────────────────────
    // Single-radio setup: selects (cs, resetPin), drives CS high (deselected), releases
    // RSTn (input; it is never driven high) and starts SPI on the VSPI pins at 1 MHz.
    static void begin(uint8_t cs, uint8_t resetPin);
    static void begin();           // begin() with the current chipSelectPin / resetPin

    // Full bring-up of the selected radio: hardReset -> DEV_ID check (dev_id_attempts
    // tries) -> wait IDLE -> softReset -> wait IDLE -> init() -> setupGPIO, TX antenna
    // delay, sender ID, applyTxRfSettings, status clear, TX/RX off.
    // Returns nullptr on success, otherwise the name of the step that failed. Never blocks
    // for more than a few seconds. Prints "[BRINGUP] DEV_ID ..." per attempt.
    static const char *bringUp(int sender_id, int tx_antenna_delay, int dev_id_attempts = 1);

    // Full register configuration from config[] (channel, preamble, PAC, data rate, ...)
    // plus OTP trims; includes its own soft reset. Precondition: chip just reset (use
    // bringUp()). Returns false if DEV_ID, IDLE, PLL lock or PGF calibration fails.
    static bool init();
    static bool writeSysConfig();  // part of init(): RF/PLL/PGF setup; false if PLL or PGF fails

    static bool     waitForIdle(int max_tries = 20, int step_ms = 50);   // polls checkForIDLE()
    static uint32_t readDevID();   // DEV_ID (0x00, 0x00); 0xDECA0302 for a DWM3000 (DW3110)

    // TX RF settings, applied after init(): low byte of RF_TX_CTRL_2 (0x07, 0x1C) = 0x34 and
    // TX_POWER (0x01, 0x0C) = 0xFDFDFDFD. Both roles call it.
    static void applyTxRfSettings();
    static void setupGPIO();       // GPIO_DIR (0x05, 0x08) = 0xF0

    // ── Ranging frames (layout: see include/uwb_config.h) ────────────────────
    // Sends [mode 1, sender ID, destination ID, frame_type] with CMD_TX_W4R, waits up to
    // 20 ms for TX done (TXFRS), then clears SYS_STATUS and re-arms the receiver (CMD_RX).
    // Returns false if TX did not complete (prints "[ERROR] TX failed: ..."); the receiver
    // is re-armed either way. Read the TX timestamp after it returns true.
    static bool sendRangingFrame(int frame_type);
    // Sends the Report: [mode 1, sender, dest, 4, t_roundB (4 bytes LE), t_replyB (4 bytes LE)]
    // with CMD_TX_W4R and returns at once; poll sentFrameSucc() for TX done.
    static void sendReport(int t_roundB, int t_replyB);
    // DS-TWR time of flight in device time units from the vest's Ra = t_roundA, Da = t_replyA,
    // the beacon's Rb = t_roundB, Db = t_replyB, and the raw clock offset of the Report
    // (getRawClockOffset()). Convert with convertToCM().
    static int  computeTofTicks(int t_roundA, int t_replyA, int t_roundB, int t_replyB, int clock_offset);
    static int  getFrameType();    // byte 3 of the last received frame (RX buffer 0x12)
    static bool isErrorFrame();    // byte 0 (mode) of the last received frame == 7
    static int  getSenderID();     // byte 1 of the last received frame
    static int  getDestinationID();// byte 2 of the last received frame

    // ── Radio settings (stored in config[]; take effect at the next init()/bringUp()) ──
    // Defaults: channel 5, preamble 128, code 9, PAC 8, 6.8 Mb/s, standard PHR at 850 kb/s.
    // Both ends must use identical settings.
    static void setChannel(uint8_t data);        // CHANNEL_5 / CHANNEL_9
    static void setPreambleLength(uint8_t data); // PREAMBLE_* code (not a symbol count)
    static void setPreambleCode(uint8_t data);   // 9..12
    static void setPACSize(uint8_t data);        // PAC4 / PAC8 / PAC16 / PAC32
    static void setDatarate(uint8_t data);       // DATARATE_6_8MB / DATARATE_850KB
    static void setPHRMode(uint8_t data);        // PHR_MODE_STANDARD / PHR_MODE_LONG
    static void setPHRRate(uint8_t data);        // PHR_RATE_6_8MB / PHR_RATE_850KB

    // ── Frame / protocol settings ─────────────────────────────────────────────
    static void setMode(int mode);               // TX buffer byte 0 (1 = ranging, 7 = error)
    static void setFrameLength(int frame_len);   // TX_FCTRL (0x00, 0x24) length = frame_len + 2-byte FCS
    // TX_ANTD (0x01, 0x04), device time units. Remembered and re-applied by writeSysConfig().
    static void setTXAntennaDelay(int delay);
    static void setSenderID(int senderID);       // stored in RAM; used by the next send
    static void setDestinationID(int destID);    // stored in RAM; used by the next send

    // ── Status checks (SYS_STATUS (0x00, 0x44) is NOT cleared by these) ──────
    // 1 = good frame received (RXFCG: FCS/CRC good), 2 = receive error, 0 = nothing yet.
    static int  receivedFrameSucc();
    static int  sentFrameSucc();   // 1 once TXFRS (frame sent) is set
    // True if the chip is in IDLE: SYS_STATE (0x0F, 0x30) or SPIRDY + RCINIT in SYS_STATUS.
    static bool checkForIDLE();
    // Reads DEV_ID; false (and "[ERROR] DEV_ID IS WRONG!") if the radio does not answer
    // correctly: unplugged, unpowered, or a bus fault.
    static bool checkSPI();

    // ── Measurements of the last received frame ──────────────────────────────
    static double        getSignalStrength();          // estimated RX power, dBm
    static double        getFirstPathSignalStrength(); // estimated first-path power, dBm
    static int           getRawClockOffset();          // (0x06, 0x29), 21-bit signed
    static long double   getClockOffset(int32_t raw_clock_offset);   // raw -> fractional offset
    static unsigned long long readRXTimestamp();   // RX_STAMP (0x0C, 0x00), 40 bits
    static unsigned long long readTXTimestamp();   // TX_STAMP (0x00, 0x74), 40 bits, of the last TX
    static int           getTXAntennaDelay();      // TX_ANTD (0x01, 0x04)

    // ── Register access ───────────────────────────────────────────────────────
    // Writes data_len bytes, little-endian. Without data_len, only as many bytes as the
    // value needs are written (at least 1): give data_len for multi-byte fields.
    static uint32_t write(int base, int sub, uint32_t data, int data_len);
    static uint32_t write(int base, int sub, uint32_t data);
    static uint32_t read(int base, int sub);       // always 4 bytes, little-endian
    static uint8_t  read8bit(int base, int sub);   // the byte at (base, sub)
    static uint32_t readOTP(uint8_t addr);         // one 32-bit OTP word

    // ── Transceiver fast commands ─────────────────────────────────────────────
    static void startTx();         // CMD_TX     (0x01)
    static void startRx();         // CMD_RX     (0x02): receiver on until a frame or error
    static void startTxThenRx();   // CMD_TX_W4R (0x0C): send, then turn the receiver on
    static void forceTRXOff();     // CMD_TXRXOFF(0x00): stop TX/RX, back to IDLE

    // ── Resets (both wipe the configuration: call bringUp() afterwards) ──────
    static void softReset();       // PMSC soft reset (after clearing the AON configuration)
    static void hardReset();       // RSTn low 10 ms, released (input), then 200 ms settle
    static void clearSystemStatus();   // write 1s to SYS_STATUS (0x00, 0x44): clears every event bit

    // ── Conversion ───────────────────────────────────────────────────────────
    static double convertToCM(int DWM3000_ps_units);   // device time units -> cm

    // The selected radio. Assign both to switch radios (between exchanges only).
    static uint8_t chipSelectPin;
    static uint8_t resetPin;

private:
    static void setBit(int reg_addr, int sub_addr, int shift, bool b);
    static void setBitHigh(int reg_addr, int sub_addr, int shift);

    static void writeFastCommand(int cmd);

    static uint32_t readOrWriteFullAddress(uint32_t base, uint32_t sub, uint32_t data,
                                           uint32_t data_len, uint32_t readWriteBit);
    static uint32_t sendBytes(int b[], int lenB, int recLen);

    static void clearAONConfig();

    static unsigned int countBits(unsigned int number);
    static int          checkForDevID();
};

extern DWM3000Class DWM3000;
