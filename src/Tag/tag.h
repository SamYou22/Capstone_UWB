#pragma once

#include <Arduino.h>

// ─── Ranging Configuration ────────────────────────────────────────────────────
#define FILTER_SIZE      30
#define MIN_DISTANCE     0
#define MAX_DISTANCE     1000.0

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
#define TRANSMIT_DELAY 0x3B9ACA00
#define TRANSMIT_DIFF  0x1FF
#define NS_UNIT        4.0064102564102564
#define PS_UNIT        15.6500400641025641
#define SPEED_OF_LIGHT 0.029979245800
#define CLOCK_OFFSET_CHAN_5_CONSTANT -0.5731e-3f
#define CLOCK_OFFSET_CHAN_9_CONSTANT -0.1252e-3f
#define NO_OFFSET 0x0
#define DEBUG_OUTPUT  0

// ─── Anchor Data Structure ────────────────────────────────────────────────────

struct AnchorData
{
    int anchor_id;

    int        t_roundA      = 0;
    int        t_replyA      = 0;
    long long  rx            = 0;
    long long  tx            = 0;
    int        clock_offset  = 0;
    int        cs            = 0;
    int        reset_pin     = 0;

    float distance                       = 0;
    float distance_history[FILTER_SIZE]  = {0};
    int   history_index                  = 0;
    float filtered_distance              = 0;

    float signal_strength    = 0;
    float fp_signal_strength = 0;
};

// ─── DWM3000 Class ────────────────────────────────────────────────────────────

class DWM3000Class
{
public:
    // Chip Setup
    static void spiSelect(uint8_t cs);
    static void begin();
    static void begin(uint8_t cs, uint8_t resetPin);
    static bool init();            // full configuration; false if DEV_ID/IDLE/PLL/PGF fails
    static bool writeSysConfig();  // false if the PLL does not lock or PGF calibration fails
    static void configureAsTX();
    static void setupGPIO();

    // Double-Sided Ranging
    static bool ds_sendFrame(int stage);
    static void ds_sendRTInfo(int t_roundB, int t_replyB);
    static int  ds_processRTInfo(int t_roundA, int t_replyA, int t_roundB, int t_replyB, int clock_offset);
    static int  ds_getStage();
    static bool ds_isErrorFrame();
    static void ds_sendErrorFrame();

    // Radio Settings
    static void setChannel(uint8_t data);
    static void setPreambleLength(uint8_t data);
    static void setPreambleCode(uint8_t data);
    static void setPACSize(uint8_t data);
    static void setDatarate(uint8_t data);
    static void setPHRMode(uint8_t data);
    static void setPHRRate(uint8_t data);

    // Protocol Settings
    static void setMode(int mode);
    static void setTXFrame(unsigned long long frame_data);
    static void setFrameLength(int frame_len);
    static void setTXAntennaDelay(int delay);
    static void setSenderID(int senderID);
    static void setDestinationID(int destID);

    // Status Checks
    static int  receivedFrameSucc();
    static int  sentFrameSucc();
    static int  getSenderID();
    static int  getDestinationID();
    static bool checkForIDLE();
    static bool checkSPI();

    // Radio Analytics
    static double        getSignalStrength();
    static double        getFirstPathSignalStrength();
    static int           getTXAntennaDelay();
    static long double   getClockOffset();
    static long double   getClockOffset(int32_t ext_clock_offset);
    static int           getRawClockOffset();
    static float         getTempInC();
    static unsigned long long readRXTimestamp();
    static unsigned long long readTXTimestamp();

    // Chip Interaction
    static uint32_t write(int base, int sub, uint32_t data, int data_len);
    static uint32_t write(int base, int sub, uint32_t data);
    static uint32_t read(int base, int sub);
    static uint8_t  read8bit(int base, int sub);
    static uint32_t readOTP(uint8_t addr);

    // Delayed Sending
    static void writeTXDelay(uint32_t delay);
    static void prepareDelayedTX();

    // Transfer / Receive Modes
    static void delayedTXThenRX();
    static void delayedTX();
    static void standardTX();
    static void standardRX();
    static void TXInstantRX();
    static void forceTRXOff();     // fast command CMD_TXRXOFF (0x00): stop TX/RX, go IDLE

    // Firmware Interaction
    static void softReset();
    static void hardReset();
    static void clearSystemStatus();

    // Hardware Status
    static void pullLEDHigh(int led);
    static void pullLEDLow(int led);

    // Calculation / Conversion
    static double convertToCM(int DWM3000_ps_units);
    static void   calculateTXRXdiff();

    // Printing
    static void printRoundTripInformation();
    static void printDouble(double val, unsigned int precision, bool linebreak);

    // Hardware pins
    static uint8_t chipSelectPin;
    static uint8_t resetPin;

private:
    static void setBit(int reg_addr, int sub_addr, int shift, bool b);
    static void setBitLow(int reg_addr, int sub_addr, int shift);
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

// ─── Anchor Helper Functions ──────────────────────────────────────────────────

bool  isValidDistance(float distance);
float calculateMedian(float arr[], int size);
void  updateFilteredDistance(AnchorData &data);
