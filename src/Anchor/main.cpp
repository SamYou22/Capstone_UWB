#include <SPI.h>


#include "anchor.h"
static int curr_stage = 0;
#define ANCHOR_ID 10
#define RESPONSE_TIMEOUT_MS 20 // Maximum time to wait for a response
unsigned long last_ranging_time = 0;
#define MAX_RETRIES 3
int retry_count = 0;

static int rx_status;
static int tx_status;

static int t_roundB = 0;
static int t_replyB = 0;

static long long rx = 0;
static long long tx = 0;

void setup()
{
  Serial.begin(115200);
  DWM3000.begin();
  DWM3000.hardReset();
  delay(200);

  if (!DWM3000.checkSPI())
  {
    Serial.println("[ERROR] Could not establish SPI Connection to DWM3000!");
    while (1)
      ;
  }

  while (!DWM3000.checkForIDLE())
  {
    Serial.println("[ERROR] IDLE1 FAILED\r");
    delay(1000);
  }

  DWM3000.softReset();
  delay(200);

  if (!DWM3000.checkForIDLE())
  {
    Serial.println("[ERROR] IDLE2 FAILED\r");
    while (1)
      ;
  }

  DWM3000.init();
  DWM3000.setupGPIO();

  // Set antenna delay - calibrate this for your hardware!
  DWM3000.setTXAntennaDelay(16350);

  // Set anchor ID
  DWM3000.setSenderID(ANCHOR_ID);

  Serial.print("> ANCHOR ");
  Serial.print(ANCHOR_ID);
  Serial.println(" - Ready for ranging <");
  Serial.print("Antenna delay set to: ");
  Serial.println(DWM3000.getTXAntennaDelay());
  Serial.println("[INFO] Setup finished.");

  DWM3000.configureAsTX();
  DWM3000.clearSystemStatus();
  DWM3000.standardRX();
}

void loop()
{
  if (DWM3000.receivedFrameSucc() == 1 && DWM3000.ds_getStage() == 1 && DWM3000.getDestinationID() == ANCHOR_ID)
  {
    // Reset session if new ranging request arrives
    if (curr_stage != 0)
    {
      Serial.println("[INFO] New request - resetting session");
      curr_stage = 0;
      t_roundB = 0;
      t_replyB = 0;
    }
  }
  switch (curr_stage)
  {
  case 0: // Await ranging
    t_roundB = 0;
    t_replyB = 0;

    if (rx_status = DWM3000.receivedFrameSucc())  // Check Poll Received
    {
      DWM3000.clearSystemStatus();
      if (rx_status == 1)
      { // If frame reception was successful
        Serial.printf("[RX] Tag packet: destination ID=%d, stage=%d\n",
                      DWM3000.getDestinationID(), DWM3000.ds_getStage());
        // Only respond if frame is addressed to us
        if (DWM3000.getDestinationID() == ANCHOR_ID)
        {
          if (DWM3000.ds_isErrorFrame())
          {
            Serial.println("[WARNING] Received error frame!");
            curr_stage = 0;
            DWM3000.standardRX();
          }
          else if (DWM3000.ds_getStage() != 1)
          {
            Serial.print("[WARNING] Unexpected stage: ");
            Serial.println(DWM3000.ds_getStage());
            DWM3000.ds_sendErrorFrame();
            DWM3000.standardRX();
            curr_stage = 0;
          }
          else
          {
            curr_stage = 1; // Move to send response
          }
        }
        else
        {
          // Not for us, go back to RX
          DWM3000.standardRX();
        }
      }
      else
      {
        Serial.printf("[RX] Poll receive failed: status=%d, SYS_STATUS=0x%08lX; destination/stage unavailable\n",
                      rx_status, (unsigned long)DWM3000.read(0x00, 0x44));
        Serial.println("[ERROR] Receiver Error occurred!");
        DWM3000.clearSystemStatus();
        DWM3000.standardRX();
      }
    }
    break;

  case 1: // Ranging received. Sending response
    DWM3000.setDestinationID(DWM3000.getSenderID());
    Serial.print("[INFO] Responding to tag chip ID: ");
    Serial.println(DWM3000.getSenderID());
    DWM3000.ds_sendFrame(2);  // Sends "Response" (Stage 2)

    rx = DWM3000.readRXTimestamp(); // Reads T2 (Time Poll Arrived)
    tx = DWM3000.readTXTimestamp(); // Reads T3 (Time Response Sent)

    t_replyB = tx - rx; // Calculates t_replyB (T3 - T2)
    curr_stage = 2; // Move to wait for Final
    last_ranging_time = millis(); // Reset timeout timer
    break;

  case 2: // Awaiting response
    if (rx_status = DWM3000.receivedFrameSucc())  // Check Final Received
    {
      retry_count = 0; // Reset on successful response
      DWM3000.clearSystemStatus();
      if (rx_status == 1)
      { // If frame reception was successful
        Serial.printf("[RX] Final packet: sender ID=%d, destination ID=%d, stage=%d\n",
                      DWM3000.getSenderID(), DWM3000.getDestinationID(), DWM3000.ds_getStage());
        if (DWM3000.ds_isErrorFrame())
        {
          Serial.println("[WARNING] Received error frame!");
          curr_stage = 0;
          DWM3000.standardRX();
        }
        else if (DWM3000.ds_getStage() != 3)
        {
          Serial.print("[WARNING] Unexpected stage: ");
          Serial.println(DWM3000.ds_getStage());
          DWM3000.ds_sendErrorFrame();
          DWM3000.standardRX();
          curr_stage = 0;
        }
        else
        {
          curr_stage = 3; // Move to calculate and report
        }
      }
      else
      {
        Serial.printf("[RX] Final receive failed: status=%d, SYS_STATUS=0x%08lX; sender/destination/stage unavailable\n",
                      rx_status, (unsigned long)DWM3000.read(0x00, 0x44));
        Serial.println("[ERROR] Receiver Error occurred!");
        DWM3000.clearSystemStatus();
        DWM3000.standardRX();
      }
    }
    else if (millis() - last_ranging_time > RESPONSE_TIMEOUT_MS)
    {
      Serial.println("[WARNING] Timeout waiting for second response");
      if (++retry_count > MAX_RETRIES)
      {
        Serial.println("[ERROR] Max retries reached, resetting radio");
        resetRadio();
        retry_count = 0;
      }
      curr_stage = 0;
      DWM3000.standardRX();
    }
    break;

  case 3: // Second response received. Sending information frame
    rx = DWM3000.readRXTimestamp(); // Reads T6 (Time Final Arrived)
    t_roundB = rx - tx; // Calculate Anchor's Round Trip: (Time Final Arrived - Time Response Sent)
    DWM3000.ds_sendRTInfo(t_roundB, t_replyB);  // Sends DATA packet containing these two integers

    curr_stage = 0; // Reset for next ranging
    DWM3000.standardRX();
    break;

  default:
    Serial.print("[ERROR] Entered unknown stage (");
    Serial.print(curr_stage);
    Serial.println("). Reverting back to stage 0");

    curr_stage = 0;
    DWM3000.standardRX();
    break;
  }
}