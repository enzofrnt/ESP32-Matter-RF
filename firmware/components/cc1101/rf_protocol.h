/**
 * rf_protocol.h
 *
 * Values shared by BOTH firmwares (matter-bridge and relay-device) for the
 * 433 MHz RF link. They must stay identical on the two sides: a mismatch is
 * silent (the radios simply never hear each other), so keep the single source
 * of truth here instead of duplicating literals in each main.
 *
 * Wire protocol (address check disabled, one sync word for both directions):
 *   SET   'S' <relay '1'..'8'> <'0'|'1'> <seq>
 *   QUERY 'Q' <relay '1'..'8'> <seq>
 *   ACK   'A' <relay '1'..'8'> ':' <'0'|'1'> <seq>
 * The <seq> byte echoes the request sequence number so the bridge can match
 * an ACK to its own transaction (correlation only, not anti-replay).
 */

#ifndef _RF_PROTOCOL_H
#define _RF_PROTOCOL_H

/* Synchronization word programmed into the CC1101 on both devices. */
#define RF_PROTO_SYNC_H 199
#define RF_PROTO_SYNC_L 10

/* Frame opcodes (first payload byte). */
#define RF_PROTO_OP_SET   'S'
#define RF_PROTO_OP_QUERY 'Q'
#define RF_PROTO_OP_ACK   'A'

/* An ACK carrying a sequence number is exactly 5 bytes: A <relay> : <state> <seq> */
#define RF_PROTO_ACK_LEN 5

#endif /* _RF_PROTOCOL_H */
