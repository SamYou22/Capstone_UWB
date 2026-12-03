#pragma once
// ─────────────────────────────────────────────────────────────────────────────
// uwb_config.h — over-the-air IDs shared by BOTH firmwares (env "tag" and env "anchor").
//
// PlatformIO puts include/ on the include path of every env, so the tag (multi-radio
// initiator, src/Tag) and the anchor (single-radio responder, src/Anchor) always agree.
//
// Frame addressing (custom 4-byte header, no IEEE 802.15.4 MAC):
//   byte 0 mode | byte 1 sender ID | byte 2 destination ID | byte 3 stage
//   - Every tag radio polls destination ANCHOR_ID.
//   - Tag radio k uses sender ID TAG_RADIO_ID_BASE + k (10, 11, 12, ...).
//   - The anchor answers the sender of the Poll, so each tag radio only accepts
//     frames addressed to its own ID.
// ─────────────────────────────────────────────────────────────────────────────

#define ANCHOR_ID          1   // the single responder's over-the-air ID
#define TAG_RADIO_ID_BASE  10  // tag radio k transmits with sender ID TAG_RADIO_ID_BASE + k
#define MAX_TAG_RADIOS     8   // anchor accepts Polls from IDs [TAG_RADIO_ID_BASE, TAG_RADIO_ID_BASE + MAX_TAG_RADIOS)

// Frame "stage" byte values (byte 3 of every ranging frame)
#define FRAME_POLL      1  // tag radio -> anchor   (T1 sent, T2 received)
#define FRAME_RESPONSE  2  // anchor   -> tag radio (T3 sent, T4 received)
#define FRAME_FINAL     3  // tag radio -> anchor   (T5 sent, T6 received)
#define FRAME_REPORT    4  // anchor   -> tag radio (carries t_roundB = T6-T3, t_replyB = T3-T2)
