// ebcore.h - EbNaut encoder core (port of the encode path of ebnaut.c v1.1)
#ifndef EBCORE_H
#define EBCORE_H

#include <stddef.h>

#define EB_MAX_CHARS 1000
#define EB_CRC_MIN   0
#define EB_CRC_MAX   31   // see ebcore.c: CRC 32 is excluded on purpose

// Predefined polynomial set aliases, in the order of ebnaut.c's polylist[].
int         eb_alias_count( void);
const char *eb_alias_name( int i);

typedef struct {
   int nchars;      // message characters (-N)
   int crclen;      // CRC length (-k)
   int qd;          // output bits per input bit (1/R)
   int qk;          // constraint length K
   int lb;          // source block length: nchars*6 + crclen
   int nsymbols;    // encoded symbols: qd * (lb + qk - 1)
   int iw;          // interleaver width
} EbInfo;

// Encode text exactly as `ebnaut -e -t -N<n> -p<code> -k<crc> -M<text>`
// with N taken as the number of characters in text.  A single trailing
// '\n' is ignored, as in ebnaut.c.  On success returns a malloc'd string
// of '0'/'1' characters (no newline) and fills *info.  On failure returns
// NULL and writes a message to err.
char *eb_encode( const char *text, const char *code, int crclen,
                 EbInfo *info, char *err, size_t errlen);

#endif
