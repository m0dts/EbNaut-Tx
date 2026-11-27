// proto.h - EbNautTx serial protocol helpers (shared by app and tests)
#ifndef PROTO_H
#define PROTO_H

#include <stddef.h>
#include <stdint.h>

// Build "$<seq> <cmd>*HH\r\n" into out.  Returns length.
int  pr_frame( int seq, const char *cmd, char *out, size_t outlen);

// Check and strip a received line (no CR/LF).  If it has a *HH checksum it
// must be correct.  Returns pointer to the content after '$' (checksum
// removed, written in place), or NULL if invalid / not a '$' line.
char *pr_check( char *line);

// Is the content a reply "<seq> OK ..." / "<seq> ERR ..."?  Returns 1 for
// OK, 0 for ERR, -1 if not a reply.  *seq and *rest are filled.
int  pr_reply( const char *content, int *seq, const char **rest);

// Pack '0'/'1' text into bytes, MSB first.  Returns byte count.
int  pr_pack( const char *bits, uint8_t *out, int max);

uint16_t pr_crc16( const uint8_t *p, int n);     // CRC-16/CCITT-FALSE

void pr_hex( const uint8_t *p, int n, char *out);     // uppercase, no spaces

// Find "key=value" in a space separated list.  Copies value; 1 if found.
int  pr_get( const char *list, const char *key, char *val, size_t vlen);

#endif
