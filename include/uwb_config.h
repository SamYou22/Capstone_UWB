#pragma once
// ─────────────────────────────────────────────────────────────────────────────
// uwb_config.h — over-the-air IDs and frame types shared by BOTH firmwares
// (env "vest" and env "beacon").
//
// PlatformIO puts include/ on the include path of every env, so the vest (multi-radio
// DS-TWR initiator, src/Vest) and the beacon (single-radio responder, src/Beacon)
// always agree on these values.
//
// Frame addressing (custom header, no IEEE 802.15.4 MAC):
//   byte 0 mode (1 = ranging, 7 = error) | byte 1 sender ID | byte 2 destination ID
//   | byte 3 frame type (FrameType below)
//   - Every vest radio polls destination BEACON_ID.
//   - Vest radio k uses sender ID VEST_RADIO_ID_BASE + k (10, 11, 12, ...).
//   - The beacon answers the sender of the Poll, so each vest radio only accepts
//     frames addressed to its own ID.
// ─────────────────────────────────────────────────────────────────────────────

#define BEACON_ID           1   // the beacon's (single responder's) over-the-air ID
#define VEST_RADIO_ID_BASE  10  // vest radio k transmits with sender ID VEST_RADIO_ID_BASE + k
#define MAX_VEST_RADIOS     8   // beacon accepts Polls from IDs [VEST_RADIO_ID_BASE, VEST_RADIO_ID_BASE + MAX_VEST_RADIOS)

// Frame type (byte 3 of every ranging frame). T1..T6 are the DS-TWR timestamps.
enum FrameType
{
    FRAME_POLL     = 1,  // vest radio -> beacon      (T1 sent, T2 received)
    FRAME_RESPONSE = 2,  // beacon     -> vest radio  (T3 sent, T4 received)
    FRAME_FINAL    = 3,  // vest radio -> beacon      (T5 sent, T6 received)
    FRAME_REPORT   = 4,  // beacon     -> vest radio  (carries t_roundB = T6-T3, t_replyB = T3-T2)
};
