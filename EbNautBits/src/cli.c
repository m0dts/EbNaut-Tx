// cli.c - command-line EbNaut bit generator
//
//   ebnaut-bits -p 8K19A [-k 16] -M "MESSAGE"   (or message on stdin)
//
// Prints the encoded symbols as '0'/'1' with no newline, the same as
//   ebnaut -e -t -N<len> -p<code> -k<crc> -M "MESSAGE"

#include "ebcore.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void usage( void)
{
   fprintf( stderr,
      "usage: ebnaut-bits -p code [-k crclen] [-v] [-M message]\n"
      "  -p code    polynomial set, e.g. 8K19A, 16K25A, or a list like 7,5\n"
      "  -k crclen  CRC length %d to %d (default 16)\n"
      "  -M text    message (otherwise read from stdin)\n"
      "  -v         print block details to stderr\n"
      "codes:", EB_CRC_MIN, EB_CRC_MAX);
   for( int i = 0; i < eb_alias_count(); i++)
      fprintf( stderr, " %s", eb_alias_name( i));
   fprintf( stderr, "\n");
   exit( 1);
}

int main( int argc, char *argv[])
{
   const char *code = NULL, *msg = NULL;
   int crclen = 16, verbose = 0;

   for( int i = 1; i < argc; i++)
   {
      const char *a = argv[i];
      if( a[0] != '-' || !a[1]) usage();
      const char *val = NULL;
      if( strchr( "pkM", a[1]))
      {
         val = a[2] ? a + 2 : (i + 1 < argc ? argv[++i] : NULL);
         if( !val) usage();
      }
      switch( a[1])
      {
         case 'p': code = val; break;
         case 'k': crclen = atoi( val); break;
         case 'M': msg = val; break;
         case 'v': verbose = 1; break;
         default: usage();
      }
   }
   if( !code) usage();

   static char buf[EB_MAX_CHARS + 16];
   if( !msg)
   {
      size_t n = fread( buf, 1, sizeof( buf) - 1, stdin);
      buf[n] = 0;
      msg = buf;
   }

   char err[200];
   EbInfo info;
   char *bits = eb_encode( msg, code, crclen, &info, err, sizeof( err));
   if( !bits)
   {
      fprintf( stderr, "ebnaut-bits: %s\n", err);
      return 1;
   }
   if( verbose)
      fprintf( stderr, "chars %d  crc %d  K %d  rate 1/%d  block %d bits  "
               "symbols %d  interleave width %d\n",
               info.nchars, info.crclen, info.qk, info.qd, info.lb,
               info.nsymbols, info.iw);
   fputs( bits, stdout);
   free( bits);
   return 0;
}
