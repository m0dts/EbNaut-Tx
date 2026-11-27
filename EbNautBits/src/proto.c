// proto.c - EbNautTx serial protocol helpers

#include "proto.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

static uint8_t xor_cs( const char *s, const char *end)
{
   uint8_t cs = 0;
   while( s < end) cs ^= (uint8_t) *s++;
   return cs;
}

int pr_frame( int seq, const char *cmd, char *out, size_t outlen)
{
   char body[400];
   snprintf( body, sizeof( body), "%d %s", seq, cmd);
   uint8_t cs = xor_cs( body, body + strlen( body));
   return snprintf( out, outlen, "$%s*%02X\r\n", body, cs);
}

static int hexv( int c)
{
   if( c >= '0' && c <= '9') return c - '0';
   c = toupper( c);
   if( c >= 'A' && c <= 'F') return c - 'A' + 10;
   return -1;
}

char *pr_check( char *line)
{
   size_t n = strlen( line);
   while( n && (line[n-1] == '\r' || line[n-1] == '\n')) line[--n] = 0;
   if( line[0] != '$') return NULL;
   char *p = line + 1;
   char *star = strrchr( p, '*');
   if( star && hexv( star[1]) >= 0 && hexv( star[2]) >= 0 && !star[3])
   {
      if( xor_cs( p, star) != (hexv( star[1]) << 4 | hexv( star[2])))
         return NULL;
      *star = 0;
   }
   return p;
}

int pr_reply( const char *c, int *seq, const char **rest)
{
   if( !isdigit( (unsigned char) *c)) return -1;
   char *e;
   long s = strtol( c, &e, 10);
   if( *e != ' ') return -1;
   e++;
   int ok;
   if( !strncmp( e, "OK", 2) && (e[2] == ' ' || !e[2])) { ok = 1; e += 2; }
   else if( !strncmp( e, "ERR", 3) && (e[3] == ' ' || !e[3])) { ok = 0; e += 3; }
   else return -1;
   if( *e == ' ') e++;
   *seq = (int) s;
   *rest = e;
   return ok;
}

int pr_pack( const char *bits, uint8_t *out, int max)
{
   int n = (int) strlen( bits), nb = (n + 7) / 8;
   if( nb > max) return -1;
   memset( out, 0, nb);
   for( int i = 0; i < n; i++)
      if( bits[i] == '1') out[i >> 3] |= 0x80 >> (i & 7);
   return nb;
}

uint16_t pr_crc16( const uint8_t *p, int n)
{
   uint16_t crc = 0xffff;
   for( int k = 0; k < n; k++)
   {
      crc ^= (uint16_t) p[k] << 8;
      for( int i = 0; i < 8; i++)
         crc = crc & 0x8000 ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
   }
   return crc;
}

void pr_hex( const uint8_t *p, int n, char *out)
{
   static const char hx[] = "0123456789ABCDEF";
   for( int i = 0; i < n; i++)
   {
      *out++ = hx[p[i] >> 4];
      *out++ = hx[p[i] & 15];
   }
   *out = 0;
}

int pr_get( const char *list, const char *key, char *val, size_t vlen)
{
   size_t kl = strlen( key);
   const char *p = list;
   while( *p)
   {
      while( *p == ' ') p++;
      if( !strncmp( p, key, kl) && p[kl] == '=')
      {
         p += kl + 1;
         size_t i = 0;
         while( *p && *p != ' ' && i + 1 < vlen) val[i++] = *p++;
         val[i] = 0;
         return 1;
      }
      while( *p && *p != ' ') p++;
   }
   return 0;
}
