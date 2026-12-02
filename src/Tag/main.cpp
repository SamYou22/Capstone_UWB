#include <SPI.h>

#include "tag.h"


// ─── System Configuration ─────────────────────────────────────────────────────
#define NUM_LOCAL_RADIOS 2
#define TAG_ID           10
#define REMOTE_ANCHOR_ID 1

// Each entry is a DWM3000 radio physically connected to this Tag ESP32.
// Both local radios ping the same remote Anchor ESP32/DWM3000.
const uint8_t tagRadioChipSelectPins[NUM_LOCAL_RADIOS] = {
    4,   // Local Tag radio 0, CS
    5    // Local Tag radio 1, CS
};

const uint8_t tagRadioResetPins[NUM_LOCAL_RADIOS] = {
    27,  // Local Tag radio 0, RST
    26   // Local Tag radio 1, RST
};

// ─── Local Radio State ───────────────────────────────────────────────────────
AnchorData tagRadios[NUM_LOCAL_RADIOS];
static int current_radio_index = 0;
static int curr_stage           = 0;
static int rx_status            = 0;
static unsigned long stage_started_at = 0;
static int retry_count          = 0;
static int consecutiveFailures  = 0;

constexpr unsigned long RESPONSE_TIMEOUT_MS = 100;
constexpr int MAX_RETRIES = 3;
constexpr unsigned long RETRY_DELAY_MS = 250;
constexpr int FULL_RESTART_FAILURES = 5;

void recoverRangingRadio()
{
    consecutiveFailures++;

    Serial.printf("[RECOVERY] Radio recovery attempt %d/%d\n",
                  consecutiveFailures, FULL_RESTART_FAILURES);

    if (consecutiveFailures >= FULL_RESTART_FAILURES)
    {
        Serial.println("[RECOVERY] Repeated failures detected; restarting ESP32");
        Serial.flush();
        ESP.restart();
    }

    DWM3000.hardReset();
    delay(300);

    if (!DWM3000.checkSPI())
    {
        Serial.println("[RECOVERY] DWM3000 SPI check failed; deferring to next recovery");
        curr_stage = 0;
        return;
    }

    DWM3000.softReset();
    delay(200);

    bool idle = false;
    for (int i = 0; i < 20; i++)
    {
        if (DWM3000.checkForIDLE())
        {
            idle = true;
            break;
        }
        delay(50);
    }

    if (!idle)
    {
        Serial.println("[RECOVERY] DWM3000 did not return to IDLE; deferring to next recovery");
        curr_stage = 0;
        return;
    }

    DWM3000.clearSystemStatus();
    DWM3000.setupGPIO();
    DWM3000.setTXAntennaDelay(16350);
    DWM3000.setSenderID(TAG_ID);
    DWM3000.configureAsTX();
    DWM3000.clearSystemStatus();
    DWM3000.standardRX();
    curr_stage = 0;
    retry_count = 0;
    delay(RETRY_DELAY_MS);
}

// ─── Anchor Management ────────────────────────────────────────────────────────

void initializeTagRadios()
{
    for (int i = 0; i < NUM_LOCAL_RADIOS; i++)
    {
        tagRadios[i].anchor_id = REMOTE_ANCHOR_ID;
        tagRadios[i].cs        = tagRadioChipSelectPins[i];
        tagRadios[i].reset_pin = tagRadioResetPins[i];

        pinMode(tagRadios[i].cs, OUTPUT);
        digitalWrite(tagRadios[i].cs, HIGH);  // keep all devices deselected until chosen
    }
}

AnchorData *getCurrentAnchor()   { return &tagRadios[current_radio_index]; }
int         getCurrentAnchorId() { return tagRadios[current_radio_index].anchor_id; }

void selectAnchorDevice(int index)
{
    if (index < 0 || index >= NUM_LOCAL_RADIOS) return;

    for (int i = 0; i < NUM_LOCAL_RADIOS; i++)
    {
        pinMode(tagRadios[i].cs, OUTPUT);
        digitalWrite(tagRadios[i].cs, HIGH);
    }

    DWM3000.chipSelectPin = tagRadios[index].cs;
    DWM3000.resetPin = tagRadios[index].reset_pin;
    digitalWrite(DWM3000.chipSelectPin, HIGH);
}

void switchToNextRadio()
{
    current_radio_index = (current_radio_index + 1) % NUM_LOCAL_RADIOS;
}

bool allRadioDistancesHaveValidData()
{
    for (int i = 0; i < NUM_LOCAL_RADIOS; i++)
        if (tagRadios[i].filtered_distance <= 0) return false;
    return true;
}

// ─── Debug / Print Helpers ────────────────────────────────────────────────────

void printAllDistances()
{
    Serial.print("Distances - ");
    for (int i = 0; i < NUM_LOCAL_RADIOS; i++)
    {
        Serial.print("A");
        Serial.print(tagRadios[i].anchor_id);
        Serial.print(": ");
        if (tagRadios[i].filtered_distance > 0)
        {
            DWM3000.printDouble(tagRadios[i].filtered_distance*0.39370079, 100, false);
            Serial.print(" in");
        }
        else
        {
            Serial.print("INVALID");
        }
        if (i < NUM_LOCAL_RADIOS - 1) Serial.print(" | ");
    }
    Serial.println();
}

// ─── Arduino Entry Points ─────────────────────────────────────────────────────

bool initializeCurrentDwm3000(int index)
{
    selectAnchorDevice(index);
    DWM3000.begin(tagRadios[index].cs, tagRadios[index].reset_pin);
    DWM3000.hardReset();
    delay(200);

    if (!DWM3000.checkSPI())
    {
        Serial.printf("[ERROR] Anchor %d SPI connection failed (CS %d, RST %d)\n",
                      tagRadios[index].anchor_id,
                      tagRadios[index].cs,
                      tagRadios[index].reset_pin);
        return false;
    }

    for (int attempt = 0; attempt < 20; attempt++)
    {
        if (DWM3000.checkForIDLE())
            break;
        if (attempt == 19)
        {
            Serial.printf("[ERROR] Anchor %d IDLE1 failed\n", tagRadios[index].anchor_id);
            return false;
        }
        delay(50);
    }

    DWM3000.softReset();
    delay(200);

    for (int attempt = 0; attempt < 20; attempt++)
    {
        if (DWM3000.checkForIDLE())
            break;
        if (attempt == 19)
        {
            Serial.printf("[ERROR] Anchor %d IDLE2 failed\n", tagRadios[index].anchor_id);
            return false;
        }
        delay(50);
    }

    DWM3000.init();
    DWM3000.setupGPIO();
    DWM3000.setTXAntennaDelay(16350);
    DWM3000.setSenderID(TAG_ID);
    DWM3000.configureAsTX();
    DWM3000.clearSystemStatus();
    DWM3000.standardRX();

    Serial.printf("[INFO] Initialized DWM3000 for remote Anchor %d (CS %d, RST %d)\n",
                  tagRadios[index].anchor_id,
                  tagRadios[index].cs,
                  tagRadios[index].reset_pin);
    return true;
}

void setup()
{
    Serial.begin(115200);
    initializeTagRadios();

    Serial.printf("Initialized %d local DWM3000 chips:\n", NUM_LOCAL_RADIOS);

    for (int i = 0; i < NUM_LOCAL_RADIOS; i++)
    {
        Serial.printf("  Chip %d -> remote Anchor ID %d, CS %d, RST %d\n",
                      i,
                      tagRadios[i].anchor_id,
                      tagRadios[i].cs,
                      tagRadios[i].reset_pin);

        if (!initializeCurrentDwm3000(i))
        {
            Serial.printf("[WARNING] DWM3000 for Anchor %d failed startup\n",
                          tagRadios[i].anchor_id);
        }
    }

    selectAnchorDevice(current_radio_index);
    DWM3000.clearSystemStatus();
    DWM3000.standardRX();

    Serial.println("> TAG - Two-Local-Radio Cycling Ranging System <");
    Serial.println("[INFO] Setup finished.");
}

void loop()
{
    selectAnchorDevice(current_radio_index);

    AnchorData *currentAnchor   = getCurrentAnchor();
    int         currentAnchorId = getCurrentAnchorId();

    switch (curr_stage)
    {
    // ── Stage 0: Start ranging with current anchor ────────────────────────────
    case 0:
        currentAnchor->t_roundA = 0;
        currentAnchor->t_replyA = 0;

        selectAnchorDevice(current_radio_index);

        
        if (!DWM3000.checkSPI())
        {
            Serial.println("[ERROR] Could not establish SPI Connection to DWM3000!");
            while (1);
        }
        DWM3000.clearSystemStatus();
        DWM3000.setSenderID(TAG_ID);
        DWM3000.setDestinationID(currentAnchorId);
        if (!DWM3000.ds_sendFrame(1))                        // Send Poll (Stage 1)
        {
            Serial.printf("[ERROR] Could not transmit Poll to Anchor %d; resetting session\n", currentAnchorId);
            retry_count++;
            curr_stage = 0;
            recoverRangingRadio();
            break;
        }
        currentAnchor->tx = DWM3000.readTXTimestamp();  // Save T1
        stage_started_at = millis();
        Serial.printf("[TX] Poll sent to Anchor %d\n", currentAnchorId);
        curr_stage = 1;
        break;

    // ── Stage 1: Await first response ────────────────────────────────────────
    case 1:
        if (rx_status = DWM3000.receivedFrameSucc())
        {
            int senderId = DWM3000.getSenderID();
            int destinationId = DWM3000.getDestinationID();
            int stage = DWM3000.ds_getStage();
            DWM3000.clearSystemStatus();

            if (rx_status == 1 && senderId == currentAnchorId &&
                destinationId == TAG_ID && stage == 2)
            {
                if (DWM3000.ds_isErrorFrame())
                {
                    Serial.printf("[WARNING] Error frame from Anchor %d\n", currentAnchorId);
                    curr_stage = 0;
                    recoverRangingRadio();
                }
                else
                {
                    retry_count = 0;
                    consecutiveFailures = 0;
                    stage_started_at = millis();
                    Serial.printf("[RX] Response from Anchor %d\n", currentAnchorId);
                    curr_stage = 2;
                }
            }
            else
            {
                Serial.printf("[WARNING] Ignoring packet: sender=%d dest=%d stage=%d (expected %d->%d stage=2)\n",
                              senderId, destinationId, stage, currentAnchorId, TAG_ID);
                DWM3000.standardRX();
            }
        }
        else if (millis() - stage_started_at > RESPONSE_TIMEOUT_MS)
        {
            Serial.printf("[WARNING] Timeout waiting for response from Anchor %d\n", currentAnchorId);
            curr_stage = 0;
            if (++retry_count > MAX_RETRIES)
            {
                Serial.println("[ERROR] Too many retries, rotating to next anchor");
                retry_count = 0;
                switchToNextRadio();
            }
            recoverRangingRadio();
        }
        break;

    // ── Stage 2: Send Final frame ─────────────────────────────────────────────
    case 2:
        currentAnchor->rx = DWM3000.readRXTimestamp();          // T4: Response arrived
        DWM3000.setSenderID(TAG_ID);
        DWM3000.setDestinationID(currentAnchorId);
        if (!DWM3000.ds_sendFrame(3))                            // Send Final (Stage 3)
        {
            Serial.printf("[ERROR] Could not transmit Final to Anchor %d; resetting session\n", currentAnchorId);
            retry_count++;
            curr_stage = 0;
            recoverRangingRadio();
            break;
        }
        currentAnchor->t_roundA = currentAnchor->rx - currentAnchor->tx;   // T4 - T1
        currentAnchor->tx = DWM3000.readTXTimestamp();           // T5: Final sent
        currentAnchor->t_replyA = currentAnchor->tx - currentAnchor->rx;   // T5 - T4
        stage_started_at = millis();
        Serial.printf("[TX] Final sent to Anchor %d\n", currentAnchorId);
        curr_stage = 3;
        break;

    // ── Stage 3: Await Report ─────────────────────────────────────────────────
    case 3:
        if (rx_status = DWM3000.receivedFrameSucc())
        {
            int senderId = DWM3000.getSenderID();
            int destinationId = DWM3000.getDestinationID();
            int stage = DWM3000.ds_getStage();
            DWM3000.clearSystemStatus();

            if (rx_status == 1 && senderId == currentAnchorId &&
                destinationId == TAG_ID && stage == 4)
            {
                if (DWM3000.ds_isErrorFrame())
                {
                    Serial.printf("[WARNING] Error report from Anchor %d\n", currentAnchorId);
                    curr_stage = 0;
                    recoverRangingRadio();
                }
                else
                {
                    currentAnchor->clock_offset = DWM3000.getRawClockOffset();
                    retry_count = 0;
                    consecutiveFailures = 0;
                    Serial.printf("[RX] Report from Anchor %d\n", currentAnchorId);
                    curr_stage = 4;
                }
            }
            else
            {
                Serial.printf("[WARNING] Ignoring report: sender=%d dest=%d stage=%d (expected %d->%d stage=4)\n",
                              senderId, destinationId, stage, currentAnchorId, TAG_ID);
                DWM3000.standardRX();
            }
        }
        else if (millis() - stage_started_at > RESPONSE_TIMEOUT_MS)
        {
            Serial.printf("[WARNING] Timeout waiting for report from Anchor %d\n", currentAnchorId);
            curr_stage = 0;
            if (++retry_count > MAX_RETRIES)
            {
                Serial.println("[ERROR] Too many retries, rotating to next anchor");
                retry_count = 0;
                switchToNextRadio();
            }
            recoverRangingRadio();
        }
        break;

    // ── Stage 4: Calculate distance ───────────────────────────────────────────
    case 4:
    {
        int ranging_time = DWM3000.ds_processRTInfo(
            currentAnchor->t_roundA,
            currentAnchor->t_replyA,
            DWM3000.read(0x12, 0x04),   // t_roundB from Report packet bytes 4-7
            DWM3000.read(0x12, 0x08),   // t_replyB from Report packet bytes 8-11
            currentAnchor->clock_offset);

        currentAnchor->distance          = DWM3000.convertToCM(ranging_time);
        currentAnchor->signal_strength   = DWM3000.getSignalStrength();
        currentAnchor->fp_signal_strength= DWM3000.getFirstPathSignalStrength();
        updateFilteredDistance(*currentAnchor);

        printAllDistances();

        switchToNextRadio();
        curr_stage = 0;
        break;
    }

    default:
        Serial.print("Entered unexpected stage (");
        Serial.print(curr_stage);
        Serial.println("). Reverting to stage 0.");
        curr_stage = 0;
        break;
    }
}
