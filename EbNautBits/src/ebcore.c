//
//  ebcore.c - EbNaut encoder core.
//
//  The character set, CRC, convolutional encoder, polynomial table and
//  interleaver below are taken from ebnaut.c v1.1 by Paul Nicholson,
//  http://abelian.org/ebnaut/, and follow it line for line so that the
//  output is identical to `ebnaut -e -t`.
//
//  Original copyright and licence of ebnaut.c:
//
//  Copyright (c) 2015 Paul Nicholson
//  All rights reserved.
//
//  Redistribution and use in source and binary forms, with or without
//  modification, are permitted provided that the following conditions
//  are met:
//  1. Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
//  2. Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in the
//     documentation and/or other materials provided with the distribution.
//
//  THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS OR
//  IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
//  OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
//  IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT,
//  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT
//  NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
//  DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
//  THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
//  (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
//  THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//

#include "ebcore.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdarg.h>
#include <ctype.h>
#include <math.h>

///////////////////////////////////////////////////////////////////////////////
//  Predefined Polynomial Sets (polylist[] from ebnaut.c v1.1)                //
///////////////////////////////////////////////////////////////////////////////

static const struct POLYLIST {
   const char *alias;
   const char *poly;
} polylist[] = {

   { "1K0", "1" },   // Uncoded messages

   { "2K3A", "7,5" },
   { "2K4A", "0xd,0xf" },
   { "2K5A", "0x13,0x1d" },
   { "2K6A", "0x2b,0x3d" },
   { "2K7A", "0x5b,0x79" },
   { "2K8A", "0xa7,0xf9" },
   { "2K9A", "0x131,0x1eb" },
   { "2K10A", "0x277,0x365" },
   { "2K11A", "0x4dd,0x7b1" },
   { "2K12A", "04335,05723" },
   { "2K13A", "010533,017661" },
   { "2K13B", "011651,014677" },
   { "2K14A", "021675,027123" },
   { "2K14B", "026651,036477" },
   { "2K15A", "047244,065231" },
   { "2K15B", "046253,077361" },
   { "2K16A", "0514576,0715022" },
   { "2K16B", "0114727,0176121" },
   { "2K17A", "0207225,0330747" },
   { "2K17B", "0213631,0353323" },
   { "2K18A", "0507517,0654315" },
   { "2K21A", "05016515,06770547" },
   { "2K23A", "051202215,066575563" },

   { "3K3A", "5,7,7" },
   { "3K4A", "013,015,017" },
   { "3K5A", "025,033,037" },
   { "3K6A", "047,053,075" },
   { "3K7A", "0x5b,0x65,0x7d" },
   { "3K8A", "0225,0331,0367" },
   { "3K9A", "0557,0663,0711" },
   { "3K10A", "01117,01365,01633" },
   { "3K11A", "02353,02671,03175" },
   { "3K12A", "04767,05723,06265" },
   { "3K13A", "010533,010675,017661" },
   { "3K14A", "021645,035661,037133" },

   { "4K13A", "011145,012477,015537,016727" },
   { "4K14A", "021113,023175,035527,035537" },
   { "4K15A", "046321,051271,063667,070535" },
   { "4K15B", "050575,051447,056533,066371" },
   { "4K16A", "0123175,0135233,0156627,0176151" },
   { "4K17A", "0235433,0247631,0264335,0311727" },
   { "4K19A", "01122645,01373343,01531175,01634157" },

   { "4K21A", "04542365,05342433,06347677,07232671" },
   { "4K23A", "022346335,024275433,035520777,036271251" },
   { "4K25A", "0106042635,0125445117,0152646773,0167561761" },

   { "8K17A", "0222537,0226345,0255077,0267667,0306347,0315117,0326721,"
              "0372751" },
   { "8K19A", "01154451,01214561,01221517,01226537,01276775,01523533,"
              "01543563,01632737" },
   { "8K21A", "04470745,04714453,05175161,05366615,06375351,06752427,"
              "06775363,07310533" },
   { "8K23A", "023372665,024534765,025561775,027325743,031716223,032210543,"
              "035451321,036744713" },
   { "8K25A", "0105341521,0111747353,0114371121,0122355637,0134552773,"
              "0150627331,0164507577,0172554315" },

   { "16K19A", "01047113,01072363,01131677,01153145,01214573,01306665,"
               "01334255,01346335,01456535,01555113,01676751,01723045,"
               "01737471,01743251,01761527,01765237" },
   { "16K21A", "04232547,04505631,05114365,05234555,05275577,05333523,"
               "05634353,05663763,05735521,06110751,06273753,06523067,"
               "06723455,07454677,07647511,07710617" },
   { "16K23A", "021570463,022334751,023471145,023564713,024225255,"
               "025336745,026522675,030653713,030664223,031367237,"
               "032361377,033355313,036377267,037212147,037352421,"
               "037553071" },
   { "16K25A", "0104722251,0107672671,0122541663,0122545535,0123470447,"
               "0125364663,0131553555,0131615665,0145114761,0145522105,"
               "0146174323,0157705733,0162370765,0166576517,0167572771,"
               "0176274217" },

   { NULL, NULL }   // Sentinel
};

int eb_alias_count( void)
{
   int n = 0;
   while( polylist[n].alias) n++;
   return n;
}

const char *eb_alias_name( int i)
{
   return i >= 0 && i < eb_alias_count() ? polylist[i].alias : NULL;
}

///////////////////////////////////////////////////////////////////////////////
//  CRC (crclist[] and make_crc() from ebnaut.c v1.1)                         //
///////////////////////////////////////////////////////////////////////////////

#define CRCBASE  0   // The CRC in the first entry of crclist[]
#define CRCMAX  32   // Max CRC in crclist[]

static const uint64_t crclist[] = {
   0x1,        // 0
   0x3,        // 1
   0x7,        // 2
   0xb,        // 3      CRC-3K
   0x13,       // 4      CCITT-4
   0x2b,       // 5      CRC-5-ITU
   0x47,       // 6      CRC-6-CDMA2000-B
   0xe5,       // 7      CRC-7-MVB
   0x137,      // 8      CRC-8F/6
   0x279,      // 9      CRC-9F/6.2
   0x537,      // 10     CRC-10F/7
   0x9eb,      // 11     CRC-11F/8
   0x149f,     // 12     CRC-12F/8.2
   0x216f,     // 13     CRC-10F/8.2
   0x46e3,     // 14     CRC-14F/8.2
   0xb48f,     // 15     CRC-15K/9
   0x11021,    // 16     CCITT-16
   0x2ed4f,    // 17     CRC-17K/10
   0x4d47b,    // 18     CRC-18K/11
   0xa3af3,    // 19     CRC-19K/12
   0x13ab0f,   // 20     CRC-20K/12
   0x2caea3,   // 21     CRC-21K/12
   0x5b9d23,   // 22     CRC-22K/13
   0x96f3a3,   // 23     CRC-23K/14
   0x16e7d23,  // 24     CRC-24K/14
   0x252399f,  // 25     CRC-25K/14
   0x4a3ecd7,  // 26     CRC-26K/16
   0xcb7aa27,  // 27
   0x19e2372b, // 28
   0x2bc2cb4d, // 29
   0x453be359, // 30
   0x8dcad4f9, // 31
   0x1741b8cd7 // 32     CRC-32K/6.1
};

//  ebnaut.c builds the polynomial bit mask with (1 << (CRCLEN - i)), a
//  32-bit int shift.  For CRCLEN <= 31 that is exact; for CRCLEN 32 it
//  overflows and the result depends on the compiler, so CRC 32 is not
//  offered here (EB_CRC_MAX is 31).

static void make_crc( int CRCLEN, const uint8_t *data, int len, uint8_t *crc)
{
   if( !CRCLEN) return;

   uint8_t poly[33];
   memset( poly, 0, 33);
   uint64_t c = crclist[CRCLEN - CRCBASE];
   for( int i = 0; i <= CRCLEN; i++)
      poly[i] = c & ((uint64_t) 1 << (CRCLEN - i)) ? 1 : 0;

   uint8_t *buf = malloc( len + CRCLEN);
   memcpy( buf, data, len);
   memset( buf + len, 0, CRCLEN);

   uint8_t *p = buf;
   for( int i = 0; i < len; i++, p++)
      if( *p) for( int j = 0; j <= CRCLEN; j++) p[j] ^= poly[j];

   memcpy( crc, buf+len, CRCLEN);
   free( buf);
}

///////////////////////////////////////////////////////////////////////////////
//  Source coding (encode_char() from ebnaut.c v1.1)                          //
///////////////////////////////////////////////////////////////////////////////

static int char_code( int c)
{
   int u = -1;
   if( c < 0 || c > 127) return -1;
   c = toupper( c);
   if( c >= 42 && c <= 59) u = c - 42;
   else
   if( c >= 63 && c <= 90) u = c - 42;
   else
   switch( c)
   {
      case '!':   u = 18;  break;
      case '=':   u = 19;  break;
      case '&':   u = 20;  break;
      case '\n':  u = 49;  break;
      case ' ':
      case '\t':  u = 50;  break;
      case '_':   u = 51;  break;
   }
   return u;
}

///////////////////////////////////////////////////////////////////////////////
//  Convolutional encoder (parse_polys(), encode() from ebnaut.c v1.1)        //
///////////////////////////////////////////////////////////////////////////////

typedef struct {
   int QK;            // Encoder length: 1 + number of memory bits
   int QD;            // Number of polynomials
   uint32_t QP[16];
   uint32_t encstate;
   uint32_t outword;
} Encoder;

static int parity32( uint32_t v)
{
   v ^= v >> 16; v ^= v >> 8; v ^= v >> 4; v ^= v >> 2; v ^= v >> 1;
   return v & 1;
}

static int ci_equal( const char *a, const char *b)
{
   while( *a && *b)
      if( toupper( (unsigned char) *a++) != toupper( (unsigned char) *b++))
         return 0;
   return *a == *b;
}

static int parse_polys( Encoder *e, const char *arg)
{
   const char *p = arg;
   char *q;

   const struct POLYLIST *list = polylist;
   while( list->alias && !ci_equal( list->alias, arg)) list++;
   if( list->alias) p = list->poly;

   e->QD = 0; e->QK = 0;
   while( 1)
   {
      uint32_t poly = (uint32_t) strtoul( p, &q, 0);
      if( p == q) break;
      if( e->QD >= 16) return 0;
      e->QP[e->QD++] = poly;

      int i = 0;
      do { poly >>= 1; i++; } while( poly != 0);
      if( i > e->QK) e->QK = i;

      p = q;
      if( *p == 0) break;
      if( *p != ',') return 0;
      p++;
   }
   return e->QD > 0 && e->QK <= 31;
}

static void encode( Encoder *e, int b)
{
   e->outword = 0;
   e->encstate |= (uint32_t) b << (e->QK-1);
   for( int i = 0; i < e->QD; i++)
      e->outword = (e->outword << 1) | parity32( e->QP[i] & e->encstate);
   e->encstate >>= 1;  // Discarding the oldest memory bit
}

///////////////////////////////////////////////////////////////////////////////
//  Interleaver (interleave() from ebnaut.c v1.1)                             //
///////////////////////////////////////////////////////////////////////////////

static int interleave( int N, int IW, int in)
{
   int H = N / IW;  // Number of rows
   int L = N % IW;
   if( L) H++;     // Extra incomplete row of length L

   int x = in % IW;
   int y = in / IW;
   if( !L || x < L) return x * H + y;
   return L * H + (x - L) * (H-1) + y;
}

///////////////////////////////////////////////////////////////////////////////
//  Encode a message: load_source() + run_encode() + send_symbol() with -t   //
///////////////////////////////////////////////////////////////////////////////

static void seterr( char *err, size_t errlen, const char *fmt, ...)
{
   if( !err || !errlen) return;
   va_list ap;
   va_start( ap, fmt);
   vsnprintf( err, errlen, fmt, ap);
   va_end( ap);
}

char *eb_encode( const char *text, const char *code, int crclen,
                 EbInfo *info, char *err, size_t errlen)
{
   Encoder e;
   memset( &e, 0, sizeof( e));

   if( !code || !*code || !parse_polys( &e, code))
   {
      seterr( err, errlen, "Unrecognised code '%s'", code ? code : "");
      return NULL;
   }
   if( crclen < EB_CRC_MIN || crclen > EB_CRC_MAX)
   {
      seterr( err, errlen, "CRC length must be %d to %d",
              EB_CRC_MIN, EB_CRC_MAX);
      return NULL;
   }

   int n = (int) strlen( text);
   if( n > 0 && text[n-1] == '\n') n--;     // as load_source()
   if( n <= 0)
   {
      seterr( err, errlen, "Message is empty");
      return NULL;
   }
   if( n > EB_MAX_CHARS)
   {
      seterr( err, errlen, "Message is longer than %d characters",
              EB_MAX_CHARS);
      return NULL;
   }

   int Nchars = n;
   int LB = Nchars * 6 + crclen;
   uint8_t *source_bits = calloc( LB + 1, 1);

   int nt = 0;
   for( int i = 0; i < n; i++)
   {
      int u = char_code( (unsigned char) text[i]);
      if( u < 0)
      {
         seterr( err, errlen, "Character %d ('%c') cannot be sent by EbNaut",
                 i + 1, isprint( (unsigned char) text[i]) ? text[i] : '?');
         free( source_bits);
         return NULL;
      }
      for( int k = 0; k < 6; k++) source_bits[nt + k] = u & (1 << k) ? 1 : 0;
      nt += 6;
   }

   make_crc( crclen, source_bits, nt, source_bits + nt);

   int Nsymbols = e.QD * (LB + e.QK - 1);
   int IW = (int) ceil( sqrt( (double) Nsymbols));

   signed char *sigbits = malloc( Nsymbols);
   int nb = 0;

   e.encstate = 0;
   for( int i = 0; i < LB; i++)
   {
      encode( &e, source_bits[i]);
      for( int j = e.QD-1; j >= 0; j--)
         sigbits[nb++] = e.outword & (1u << j) ? 1 : -1;
   }

   // One flushing bit for each encoder memory cell
   for( int i = 0; i < e.QK-1; i++)
   {
      encode( &e, 0);
      for( int j = e.QD-1; j >= 0; j--)
         sigbits[nb++] = e.outword & (1u << j) ? 1 : -1;
   }

   char *out = malloc( Nsymbols + 1);
   for( int i = 0; i < Nsymbols; i++)
      out[i] = sigbits[interleave( Nsymbols, IW, i)] > 0 ? '1' : '0';
   out[Nsymbols] = 0;

   free( sigbits);
   free( source_bits);

   if( info)
   {
      info->nchars = Nchars;
      info->crclen = crclen;
      info->qd = e.QD;
      info->qk = e.QK;
      info->lb = LB;
      info->nsymbols = Nsymbols;
      info->iw = IW;
   }
   return out;
}
