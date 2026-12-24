// gui.c - EbNaut Bits: EbNaut encoder + EbNautTx (Arduino) control panel

#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <commdlg.h>
#include <commctrl.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include "ebcore.h"
#include "proto.h"

#include "version.h"

#define APP_TITLE "EbNaut Bits"
#define WIN_TITLE APP_TITLE " " VER_STR " - EbNaut encoder and EbNautTx control"

enum {
   ID_MSG = 100, ID_CODE, ID_CRC, ID_PERIOD, ID_CARRIER, ID_EVERY, ID_INVERT,
   ID_ENABLE, ID_OUT, ID_COPY, ID_SAVE, ID_PORT, ID_REFRESH, ID_CONNECT,
   ID_READ, ID_SEND, ID_STOP, ID_SYNC, ID_CONSOLE, ID_CLEAR,
   ID_TAB, ID_CTHRESH, ID_CBW, ID_CMEAS, ID_CMEASBW, ID_PASS
};

#define WM_APP_STATUS   (WM_APP + 1)   // lParam: char* ($ST content)
#define WM_APP_LOG      (WM_APP + 3)   // lParam: char*
#define WM_APP_JOBDONE  (WM_APP + 4)   // wParam: ok, lParam: char*
#define WM_APP_PROGRESS (WM_APP + 5)   // lParam: char*
#define WM_APP_SETTINGS (WM_APP + 6)   // lParam: ArdSettings*
#define WM_APP_DISCONN  (WM_APP + 7)


typedef struct {
   char carrier[16], symbol[16], every[16], invert[4], enable[4];
   char code[16], crc[8], nbits[16], bcrc[8], valid[4], cap[16], ver[16];
   char gpsinfo[200];                   // "gpsmod=.. gpsfw=.. gpssw=.. gpshw=.." from GET
   char msg[160];
} ArdSettings;

static HWND hMain, hMsg, hCode, hCrc, hPeriod, hCarrier, hEvery, hInvert,
            hEnable, hOut, hCopy, hSave, hStatus, hInfo, hHelp;
static HWND hPort, hRefresh, hConnect, hRead, hSend, hStop, hSync, hPass,
            hArdStatus, hArdResult, hConsole, hClear, hGps1, hGps2;
static HWND hL[8];
static HWND hGrpArd, hGrpGps, hGrpLog;
static HFONT fontUI, fontMono, fontBold;
static int dpi = 96;
static char *curBits = NULL;
static EbInfo curInfo;
static int ardCap = 0;                 // bit capacity reported by Arduino

static int S( int v) { return MulDiv( v, dpi, 96); }

// --------------------------------------------------------------------------
//  Serial port
// --------------------------------------------------------------------------

static HANDLE hCom = INVALID_HANDLE_VALUE;
static HANDLE hReaderThread;
static volatile LONG readerStop;
static CRITICAL_SECTION csReply;
static HANDLE evReply;
static int expSeq, gotOk;
static char gotText[512];
static int seqCounter;
static volatile LONG jobBusy;
static volatile LONG sawNmea;          // GPS sentences arriving: Arduino in passthrough

static char *dupstr( const char *s)
{
   size_t n = strlen( s) + 1;
   char *p = malloc( n);
   memcpy( p, s, n);
   return p;
}

static void post_text( UINT msg, WPARAM wp, const char *s)
{
   if( !PostMessageA( hMain, msg, wp, (LPARAM) dupstr( s))) {}
}

static void reader_line( char *line)
{
   size_t len = strlen( line);
   while( len && (line[len-1] == '\r' || line[len-1] == '\n')) line[--len] = 0;
   char *c = pr_check( line);
   if( !c)
   {
      if( line[0] && line[0] != '$') post_text( WM_APP_LOG, 0, line);
      return;
   }
   // $GPRMC, $GNGGA ...: raw GPS output, so the Arduino is in passthrough
   if( c[0] == 'G' && isupper( (unsigned char) c[1]) && isupper( (unsigned char) c[2]) &&
       isupper( (unsigned char) c[3]) && isupper( (unsigned char) c[4]) && c[5] == ',')
   {
      InterlockedExchange( &sawNmea, 1);
      return;
   }
   int seq; const char *rest;
   int r = pr_reply( c, &seq, &rest);
   if( r >= 0)
   {
      EnterCriticalSection( &csReply);
      if( seq == expSeq)
      {
         gotOk = r;
         snprintf( gotText, sizeof( gotText), "%s", rest);
         expSeq = -1;
         SetEvent( evReply);
      }
      LeaveCriticalSection( &csReply);
      return;
   }
   if( !strncmp( c, "ST ", 3)) post_text( WM_APP_STATUS, 0, c + 3);
   else if( !strncmp( c, "LOG ", 4)) post_text( WM_APP_LOG, 0, c + 4);
}

static DWORD WINAPI reader_proc( LPVOID arg)
{
   (void) arg;
   char line[600];
   int n = 0;
   uint8_t buf[256];
   while( !readerStop)
   {
      DWORD got = 0;
      if( !ReadFile( hCom, buf, sizeof( buf), &got, NULL))
      {
         if( !readerStop) PostMessageA( hMain, WM_APP_DISCONN, 0, 0);
         break;
      }
      for( DWORD i = 0; i < got; i++)
      {
         char ch = (char) buf[i];
         if( ch == '\n')
         {
            line[n] = 0;
            reader_line( line);
            n = 0;
         }
         else if( n < (int) sizeof( line) - 1) line[n++] = ch;
      }
   }
   return 0;
}

static int write_all( const void *p, DWORD n)
{
   DWORD done = 0;
   while( done < n)
   {
      DWORD w = 0;
      if( !WriteFile( hCom, (const char *) p + done, n - done, &w, NULL)) return 0;
      done += w;
   }
   return 1;
}

// Send a command, wait for its reply.  1 = OK, 0 = ERR, -1 = no reply.
static int transact_n( const char *cmd, char *reply, size_t rlen, int attempts)
{
   for( int attempt = 0; attempt < attempts; attempt++)
   {
      char frame[512];
      int seq = seqCounter = seqCounter % 60000 + 1;
      int len = pr_frame( seq, cmd, frame, sizeof( frame));
      EnterCriticalSection( &csReply);
      expSeq = seq;
      ResetEvent( evReply);
      LeaveCriticalSection( &csReply);
      if( !write_all( frame, len)) return -1;
      if( WaitForSingleObject( evReply, 2000) == WAIT_OBJECT_0)
      {
         if( reply) snprintf( reply, rlen, "%s", gotText);
         return gotOk;
      }
   }
   if( reply) snprintf( reply, rlen, "no reply from Arduino");
   return -1;
}

static int transact( const char *cmd, char *reply, size_t rlen)
{
   return transact_n( cmd, reply, rlen, 6);
}

static void close_port( void)
{
   if( hCom == INVALID_HANDLE_VALUE) return;
   InterlockedExchange( &readerStop, 1);
   HANDLE h = hCom;
   CancelIoEx( h, NULL);
   if( hReaderThread)
   {
      WaitForSingleObject( hReaderThread, 1000);
      CloseHandle( hReaderThread);
      hReaderThread = NULL;
   }
   CloseHandle( h);
   hCom = INVALID_HANDLE_VALUE;
}

static int open_port( const char *name, char *err, size_t elen)
{
   char path[64];
   snprintf( path, sizeof( path), "\\\\.\\%s", name);
   HANDLE h = CreateFileA( path, GENERIC_READ | GENERIC_WRITE, 0, NULL,
                           OPEN_EXISTING, 0, NULL);
   if( h == INVALID_HANDLE_VALUE)
   {
      snprintf( err, elen, "Could not open %s (in use by another program?)", name);
      return 0;
   }
   DCB dcb;
   memset( &dcb, 0, sizeof( dcb));
   dcb.DCBlength = sizeof( dcb);
   GetCommState( h, &dcb);
   dcb.BaudRate = 9600;      // see EbNautTx.ino: SoftwareSerial
   dcb.ByteSize = 8;
   dcb.Parity = NOPARITY;
   dcb.StopBits = ONESTOPBIT;
   dcb.fBinary = TRUE;
   dcb.fParity = FALSE;
   dcb.fOutxCtsFlow = FALSE;
   dcb.fOutxDsrFlow = FALSE;
   dcb.fDtrControl = DTR_CONTROL_DISABLE;    // don't reset the Arduino
   dcb.fRtsControl = RTS_CONTROL_DISABLE;
   dcb.fOutX = dcb.fInX = FALSE;
   if( !SetCommState( h, &dcb))
   {
      CloseHandle( h);
      snprintf( err, elen, "Could not set up %s", name);
      return 0;
   }
   COMMTIMEOUTS to;
   memset( &to, 0, sizeof( to));
   to.ReadIntervalTimeout = MAXDWORD;
   to.ReadTotalTimeoutMultiplier = MAXDWORD;
   to.ReadTotalTimeoutConstant = 50;
   to.WriteTotalTimeoutConstant = 2000;
   SetCommTimeouts( h, &to);
   PurgeComm( h, PURGE_RXCLEAR | PURGE_TXCLEAR);

   hCom = h;
   InterlockedExchange( &readerStop, 0);
   hReaderThread = CreateThread( NULL, 0, reader_proc, NULL, 0, NULL);
   return 1;
}

static void list_ports( void)
{
   char cur[32] = "";
   GetWindowTextA( hPort, cur, sizeof( cur));
   SendMessageA( hPort, CB_RESETCONTENT, 0, 0);

   HKEY k;
   if( RegOpenKeyExA( HKEY_LOCAL_MACHINE, "HARDWARE\\DEVICEMAP\\SERIALCOMM", 0,
                      KEY_READ, &k) == ERROR_SUCCESS)
   {
      for( DWORD i = 0; ; i++)
      {
         char name[256], val[64];
         DWORD nl = sizeof( name), vl = sizeof( val), type;
         if( RegEnumValueA( k, i, name, &nl, NULL, &type, (BYTE *) val, &vl)
             != ERROR_SUCCESS) break;
         if( type != REG_SZ) continue;
         val[sizeof( val) - 1] = 0;
         SendMessageA( hPort, CB_ADDSTRING, 0, (LPARAM) val);
      }
      RegCloseKey( k);
   }
   int n = (int) SendMessageA( hPort, CB_GETCOUNT, 0, 0);
   int sel = cur[0] ? (int) SendMessageA( hPort, CB_FINDSTRINGEXACT, -1, (LPARAM) cur)
                    : -1;
   if( sel < 0) sel = n - 1;      // usually the newest (USB) port is last
   SendMessageA( hPort, CB_SETCURSEL, sel, 0);
}

// --------------------------------------------------------------------------
//  Jobs (run on a worker thread, one at a time)
// --------------------------------------------------------------------------

enum { JOB_READ, JOB_SEND, JOB_STOP, JOB_SYNC, JOB_PASS };
static volatile LONG passDone;        // PASS accepted: close the port

// Take the Arduino out of GPS passthrough mode (ignored if it isn't in it).
static void send_pass_exit( void)
{
   const char *body = "PEBN,EXIT";
   unsigned cs = 0;
   for( const char *p = body; *p; p++) cs ^= (unsigned char) *p;
   char f[32];
   int n = snprintf( f, sizeof( f), "$%s*%02X\r\n", body, cs);
   write_all( f, n);
   Sleep( 300);
}

typedef struct {
   int type;
   int arg;
   char set[300];         // SET arguments
   char msg[160];
   char *bits;
} Job;

static void progress( const char *s) { post_text( WM_APP_PROGRESS, 0, s); }

static int job_read( char *res, size_t rlen)
{
   char r[512];
   ArdSettings *a = calloc( 1, sizeof( ArdSettings));
   int ok = transact( "GET", r, sizeof( r));
   if( ok != 1) { snprintf( res, rlen, "Read failed: %s", r); free( a); return 0; }
   pr_get( r, "carrier", a->carrier, sizeof( a->carrier));
   pr_get( r, "symbol", a->symbol, sizeof( a->symbol));
   pr_get( r, "every", a->every, sizeof( a->every));
   pr_get( r, "invert", a->invert, sizeof( a->invert));
   pr_get( r, "enable", a->enable, sizeof( a->enable));
   pr_get( r, "code", a->code, sizeof( a->code));
   pr_get( r, "crc", a->crc, sizeof( a->crc));
   pr_get( r, "nbits", a->nbits, sizeof( a->nbits));
   pr_get( r, "bcrc", a->bcrc, sizeof( a->bcrc));
   pr_get( r, "valid", a->valid, sizeof( a->valid));
   pr_get( r, "cap", a->cap, sizeof( a->cap));
   pr_get( r, "ver", a->ver, sizeof( a->ver));
   const char *g = strstr( r, "gpsmod=");
   if( g) snprintf( a->gpsinfo, sizeof( a->gpsinfo), "%s", g);
   ok = transact( "MSG?", r, sizeof( r));
   if( ok == 1) snprintf( a->msg, sizeof( a->msg), "%s", r);
   PostMessageA( hMain, WM_APP_SETTINGS, 0, (LPARAM) a);
   snprintf( res, rlen, "Settings read from Arduino.");
   return 1;
}

static int job_send( Job *j, char *res, size_t rlen)
{
   char r[512], cmd[400];

   if( transact( "GET", r, sizeof( r)) != 1)
   { snprintf( res, rlen, "Send failed: %s", r); return 0; }
   char cap[16] = "0";
   pr_get( r, "cap", cap, sizeof( cap));
   int nbits = (int) strlen( j->bits);
   if( nbits > atoi( cap))
   {
      snprintf( res, rlen, "Message too long for the Arduino: %d bits, room for %s.",
                nbits, cap);
      return 0;
   }

   progress( "Sending settings...");
   snprintf( cmd, sizeof( cmd), "SET %s", j->set);
   int ok = transact( cmd, r, sizeof( r));
   if( ok != 1) goto fail;
   snprintf( cmd, sizeof( cmd), "MSG %s", j->msg);
   ok = transact( cmd, r, sizeof( r));
   if( ok != 1) goto fail;

   uint8_t packed[8192];
   int nbytes = pr_pack( j->bits, packed, sizeof( packed));
   uint16_t crc = pr_crc16( packed, nbytes);

   snprintf( cmd, sizeof( cmd), "BB %d", nbits);
   ok = transact( cmd, r, sizeof( r));
   if( ok != 1) goto fail;
   for( int off = 0; off < nbytes; off += 32)
   {
      int n = nbytes - off < 32 ? nbytes - off : 32;
      char hx[80];
      pr_hex( packed + off, n, hx);
      snprintf( cmd, sizeof( cmd), "BW %d %s", off, hx);
      ok = transact( cmd, r, sizeof( r));
      if( ok != 1) goto fail;
      char pg[80];
      snprintf( pg, sizeof( pg), "Sending bits... %d%%", (off + n) * 100 / nbytes);
      progress( pg);
   }
   snprintf( cmd, sizeof( cmd), "BE %04X", crc);
   ok = transact( cmd, r, sizeof( r));
   if( ok != 1)
   {
      // A lost reply makes the retry fail with "no BB": check what's stored.
      char g[512], v[8] = "", bc[8] = "", nb[16] = "";
      if( transact( "GET", g, sizeof( g)) != 1) goto fail;
      pr_get( g, "valid", v, sizeof( v));
      pr_get( g, "bcrc", bc, sizeof( bc));
      pr_get( g, "nbits", nb, sizeof( nb));
      if( strcmp( v, "1") || strtoul( bc, NULL, 16) != crc || atoi( nb) != nbits)
         goto fail;
   }
   job_read( r, sizeof( r));
   snprintf( res, rlen, "Sent to Arduino: %d bits (CRC %04X verified), settings saved.",
             nbits, crc);
   return 1;

fail:
   if( ok == 0 && strstr( r, "busy"))
      snprintf( res, rlen, "Arduino is transmitting. Press Stop TX first, "
                           "or wait until it finishes.");
   else
      snprintf( res, rlen, "Send failed: %s", r);
   return 0;
}

static DWORD WINAPI job_proc( LPVOID arg)
{
   Job *j = arg;
   char res[512] = "", r[512];
   int ok = 0;
   switch( j->type)
   {
      case JOB_READ:
         if( j->arg)                            // on connect
         {
            // Take the Arduino out of GPS passthrough.  Boards that reset when the port
            // opens can miss the first exit line (bootloader), so keep sending it until
            // the Arduino answers.  The firmware ignores it when not in passthrough.
            InterlockedExchange( &sawNmea, 0);
            for( int i = 0; i < 6; i++)
            {
               send_pass_exit();
               if( transact_n( "VER", r, sizeof( r), 1) == 1) break;
               progress( sawNmea ? "Arduino is in GPS passthrough mode, switching back..."
                                 : "Waiting for the Arduino (it may be restarting)...");
            }
         }
         ok = job_read( res, sizeof( res));
         break;
      case JOB_PASS:
         ok = transact( "PASS", r, sizeof( r)) == 1;
         if( ok) InterlockedExchange( &passDone, 1);
         snprintf( res, sizeof( res), ok ? "GPS passthrough on: the Arduino is now a plain "
                  "GPS on this COM port (no transmitting). Connect again to leave it."
                  : "Passthrough failed: %s", r);
         break;
      case JOB_SEND: ok = job_send( j, res, sizeof( res)); break;
      case JOB_STOP:
         ok = transact( "SET enable=0", r, sizeof( r)) == 1 &&
              transact( "STOP", r, sizeof( r)) == 1;
         snprintf( res, sizeof( res), ok ? "Transmission stopped and disabled. "
                  "Tick Transmit enabled and Send to start again." : "Stop failed: %s", r);
         break;
      case JOB_SYNC:
         ok = transact( "SYNC", r, sizeof( r)) == 1;
         snprintf( res, sizeof( res), ok ? "Re-locking to GPS..." : "Resync failed: %s", r);
         break;
   }
   free( j->bits);
   free( j);
   post_text( WM_APP_JOBDONE, ok, res);
   return 0;
}

static void set_job_ui( int busy)
{
   int conn = hCom != INVALID_HANDLE_VALUE;
   EnableWindow( hRead, conn && !busy);
   EnableWindow( hSend, conn && !busy);
   EnableWindow( hStop, conn && !busy);
   EnableWindow( hSync, conn && !busy);
   EnableWindow( hPass, conn && !busy);
}

static int start_job( Job *j)
{
   if( hCom == INVALID_HANDLE_VALUE)
   {
      SetWindowTextA( hArdResult, "Not connected.");
      free( j->bits); free( j);
      return 0;
   }
   if( InterlockedCompareExchange( &jobBusy, 1, 0))
   {
      SetWindowTextA( hArdResult, "Busy - wait for the current operation.");
      free( j->bits); free( j);
      return 0;
   }
   set_job_ui( 1);
   HANDLE t = CreateThread( NULL, 0, job_proc, j, 0, NULL);
   if( t) CloseHandle( t);
   return 1;
}

// --------------------------------------------------------------------------
//  Encoder side
// --------------------------------------------------------------------------

static void fmt_duration( double secs, char *buf, size_t len)
{
   long s = (long)(secs + 0.5);
   if( s >= 3600)
      snprintf( buf, len, "%ldh %02ldm %02lds", s / 3600, (s / 60) % 60, s % 60);
   else
      snprintf( buf, len, "%ldm %02lds", s / 60, s % 60);
}

// --------------------------------------------------------------------------
//  Link budget tab
// --------------------------------------------------------------------------

static HWND hTab, hCThresh, hCBw, hCMeas, hCMeasBw, hCOut, hCOut2, hCNote, hCL[4], hCGrp1,
            hCGrp2, hCGrp3;
static int curPage;

static int is_calc( HWND h)
{
   HWND c[] = { hCThresh, hCBw, hCMeas, hCMeasBw, hCOut, hCOut2, hCNote, hCL[0], hCL[1],
                hCL[2], hCL[3], hCGrp1, hCGrp2, hCGrp3 };
   for( unsigned i = 0; i < sizeof( c) / sizeof( c[0]); i++) if( c[i] == h) return 1;
   return 0;
}

static BOOL CALLBACK show_child( HWND h, LPARAM page)
{
   if( h != hTab && GetParent( h) == hMain)
      ShowWindow( h, is_calc( h) == (page == 1) ? SW_SHOW : SW_HIDE);
   return TRUE;
}

static void show_page( int page)
{
   curPage = page;
   EnumChildWindows( hMain, show_child, page);
}

static int get_num( HWND h, double *v)
{
   char b[40], *e;
   GetWindowTextA( h, b, sizeof( b));
   char *p = b;
   while( *p == ' ') p++;
   if( !*p) return 0;
   *v = strtod( p, &e);
   while( *e == ' ') e++;
   return !*e;
}

static void calc_update( void)
{
   if( !hCOut) return;
   char t[1500], u[1000];
   char code[32];
   GetWindowTextA( hCode, code, sizeof( code));

   double period;
   if( !curBits || !get_num( hPeriod, &period) || period <= 0)
   {
      SetWindowTextA( hCOut, curBits ? "Enter the symbol period on the Encoder tab."
                                     : "Enter a valid message on the Encoder tab first.");
      SetWindowTextA( hCOut2, "");
      return;
   }

   int nb = curInfo.lb, n = curInfo.qd, k = curInfo.qk, ns = curInfo.nsymbols;
   double T = ns * period;
   double gain = 10.0 * log10( T / nb);
   char dur[40];
   fmt_duration( T, dur, sizeof( dur));

   // ---- Left column: message figures and the S/N required
   int o = snprintf( t, sizeof( t),
      "Message     %d chars, CRC %d, %s\r\n"
      "Code        rate 1/%d, K = %d, %g s symbols\r\n"
      "Info bits   Nb = %d x 6 + %d = %d\r\n"
      "Symbols     Ns = %d x (%d + %d - 1) = %d\r\n"
      "Length      T = %.0f s  (%s)\r\n"
      "Gain        10 log10(T / Nb) = %+.1f dB\r\n",
      curInfo.nchars, curInfo.crclen, code,
      n, k, period,
      curInfo.nchars, curInfo.crclen, nb,
      n, nb, k, ns,
      T, dur, gain);

   double thr = 2.0, bw = 2500.0;
   int okT = get_num( hCThresh, &thr), okB = get_num( hCBw, &bw) && bw > 0;
   if( !okT || !okB)
      snprintf( t + o, sizeof( t) - o, "\r\nEnter the decoder threshold and the bandwidth.");
   else
   {
      double req1 = thr - gain, reqB = req1 - 10.0 * log10( bw);
      snprintf( t + o, sizeof( t) - o,
         "\r\nRequired carrier S/N for Eb/N0 %+.1f dB:\r\n"
         "   %+.1f dB in 1 Hz  (S/N0 %+.1f dB-Hz)\r\n"
         "   %+.1f dB in %g Hz\r\n",
         thr, req1, req1, reqB, bw);
   }
   SetWindowTextA( hCOut, t);

   // ---- Right column: what a measured S/N gives
   double meas, mbw = 1.0;
   if( !get_num( hCMeas, &meas))
      snprintf( u, sizeof( u), "Enter a measured carrier S/N, and the bandwidth it\r\n"
                               "was measured in, to see the expected Eb/N0 and\r\n"
                               "your margin over the decoder threshold.");
   else if( !get_num( hCMeasBw, &mbw) || mbw <= 0)
      snprintf( u, sizeof( u), "Enter the bandwidth the S/N was measured in.");
   else
   {
      double sn0 = meas + 10.0 * log10( mbw);
      double ebn0 = sn0 + gain;
      int o2 = snprintf( u, sizeof( u),
         "Measured    %+.1f dB in %g Hz\r\n"
         "S/N0        %+.1f dB-Hz\r\n"
         "Gain        %+.1f dB\r\n"
         "Eb/N0       %+.1f dB  (S/N0 + gain)\r\n",
         meas, mbw, sn0, gain, ebn0);
      if( okT)
      {
         double margin = ebn0 - thr;
         snprintf( u + o2, sizeof( u) - o2,
            "\r\nThreshold   %+.1f dB\r\n"
            "Margin      %+.1f dB\r\n"
            "            %s\r\n",
            thr, margin,
            margin >= 3 ? "comfortable, should decode" :
            margin >= 0 ? "marginal, may decode" : "below threshold, unlikely");
      }
   }
   SetWindowTextA( hCOut2, u);
}

static int everyBad, everySuggest;     // start interval shorter than the transmission
static HBRUSH warnBrush;

// Smallest interval (min) dividing 1440 that the transmission fits in, 0 if none.
static int suggest_every( double txsecs)
{
   for( int m = 1; m <= 1440; m++)
      if( 1440 % m == 0 && m * 60.0 >= txsecs) return m;
   return 0;
}

static void update_info( void)
{
   char info[600];
   int wasBad = everyBad;
   everyBad = 0;
   if( !curBits)
   {
      SetWindowTextA( hInfo, "");
      if( wasBad) { InvalidateRect( hEvery, NULL, TRUE); InvalidateRect( hInfo, NULL, TRUE); }
      calc_update();
      return;
   }

   char pbuf[32];
   GetWindowTextA( hPeriod, pbuf, sizeof( pbuf));
   double period = atof( pbuf);
   GetWindowTextA( hEvery, pbuf, sizeof( pbuf));
   int every = atoi( pbuf);

   int n = snprintf( info, sizeof( info),
      "%d symbols   (%d chars x 6 + CRC %d = %d bits, K=%d, rate 1/%d)",
      curInfo.nsymbols, curInfo.nchars, curInfo.crclen, curInfo.lb,
      curInfo.qk, curInfo.qd);
   if( period > 0)
   {
      char d[40];
      fmt_duration( period * curInfo.nsymbols, d, sizeof( d));
      n += snprintf( info + n, sizeof( info) - n,
                     "\r\nTransmission time at %g s/symbol: %s", period, d);
   }
   double txsecs = period * curInfo.nsymbols;
   int tooShort = period > 0 && every > 0 && every * 60.0 < txsecs;
   int noDivide = every <= 0 || every > 1440 || 1440 % every;
   if( tooShort || noDivide)
   {
      everyBad = 1;
      // smallest valid interval >= both the typed value and the transmission
      double need = every * 60.0 > txsecs ? every * 60.0 : txsecs;
      everySuggest = suggest_every( need);
      const char *why = tooShort ? "LONGER THAN the start interval"
                                 : "START INTERVAL must divide 1440";
      if( everySuggest)
         n += snprintf( info + n, sizeof( info) - n,
                        "   -  %s: suggest every %d min", why, everySuggest);
      else
         n += snprintf( info + n, sizeof( info) - n, "   -  %s", why);
   }
   if( ardCap)
      snprintf( info + n, sizeof( info) - n, curInfo.nsymbols <= ardCap ?
                "   -  fits the Arduino (%d max)" : "   -  TOO LONG for the Arduino (%d max)",
                ardCap);
   SetWindowTextA( hInfo, info);
   if( everyBad != wasBad) InvalidateRect( hEvery, NULL, TRUE);
   InvalidateRect( hInfo, NULL, TRUE);
   calc_update();
}

static void regenerate( void)
{
   char msg[EB_MAX_CHARS + 8], code[64], crcs[16];
   GetWindowTextA( hMsg, msg, sizeof( msg));
   GetWindowTextA( hCode, code, sizeof( code));
   GetWindowTextA( hCrc, crcs, sizeof( crcs));

   free( curBits);
   curBits = NULL;

   if( !msg[0])
   {
      SetWindowTextA( hStatus, "Type a message to encode.");
      SetWindowTextA( hOut, "");
      EnableWindow( hCopy, FALSE); EnableWindow( hSave, FALSE);
      update_info();
      return;
   }

   char err[200];
   curBits = eb_encode( msg, code, atoi( crcs), &curInfo, err, sizeof( err));
   if( !curBits)
   {
      SetWindowTextA( hStatus, err);
      SetWindowTextA( hOut, "");
      EnableWindow( hCopy, FALSE); EnableWindow( hSave, FALSE);
   }
   else
   {
      char st[200];
      snprintf( st, sizeof( st),
                "%d characters  -  same as: ebnaut -e -t -N%d -p%s -k%d",
                curInfo.nchars, curInfo.nchars, code, curInfo.crclen);
      SetWindowTextA( hStatus, st);
      SetWindowTextA( hOut, curBits);
      EnableWindow( hCopy, TRUE); EnableWindow( hSave, TRUE);
   }
   update_info();
}

static void copy_bits( void)
{
   if( !curBits || !OpenClipboard( hMain)) return;
   EmptyClipboard();
   size_t n = strlen( curBits) + 1;
   HGLOBAL g = GlobalAlloc( GMEM_MOVEABLE, n);
   if( g)
   {
      memcpy( GlobalLock( g), curBits, n);
      GlobalUnlock( g);
      SetClipboardData( CF_TEXT, g);
   }
   CloseClipboard();
   SetWindowTextA( hStatus, "Bits copied to the clipboard.");
}

static void save_bits( void)
{
   if( !curBits) return;
   char file[MAX_PATH] = "encoded.txt";
   OPENFILENAMEA ofn;
   memset( &ofn, 0, sizeof( ofn));
   ofn.lStructSize = sizeof( ofn);
   ofn.hwndOwner = hMain;
   ofn.lpstrFilter = "Text files (*.txt)\0*.txt\0All files (*.*)\0*.*\0";
   ofn.lpstrFile = file;
   ofn.nMaxFile = sizeof( file);
   ofn.lpstrDefExt = "txt";
   ofn.Flags = OFN_OVERWRITEPROMPT | OFN_PATHMUSTEXIST;
   if( !GetSaveFileNameA( &ofn)) return;

   FILE *f = fopen( file, "wb");
   if( !f)
   {
      MessageBoxA( hMain, "Could not write the file.", APP_TITLE, MB_ICONERROR);
      return;
   }
   fputs( curBits, f);            // no newline at the end, as ebnaut -t
   fclose( f);
   char st[MAX_PATH + 32];
   snprintf( st, sizeof( st), "Saved %s", file);
   SetWindowTextA( hStatus, st);
}

// --------------------------------------------------------------------------
//  Arduino actions from the UI
// --------------------------------------------------------------------------

static Job *new_job( int type)
{
   Job *j = calloc( 1, sizeof( Job));
   j->type = type;
   return j;
}

static int get_int( HWND h, int lo, int hi, const char *what, int *v)
{
   char b[32];
   GetWindowTextA( h, b, sizeof( b));
   char *e;
   long x = strtol( b, &e, 10);
   while( *e == ' ') e++;
   if( !b[0] || *e || x < lo || x > hi)
   {
      char m[160];
      snprintf( m, sizeof( m), "%s must be a whole number from %d to %d.", what, lo, hi);
      MessageBoxA( hMain, m, APP_TITLE, MB_ICONWARNING);
      SetFocus( h);
      return 0;
   }
   *v = (int) x;
   return 1;
}

static void do_send( void)
{
   if( !curBits)
   {
      MessageBoxA( hMain, "There is no valid encoded message to send.", APP_TITLE,
                   MB_ICONWARNING);
      return;
   }
   int carrier, symbol, every;
   if( !get_int( hCarrier, 2, 65536, "Carrier (Hz)", &carrier)) return;
   if( !get_int( hPeriod, 1, 3600, "Symbol period (s) for the Arduino", &symbol)) return;
   if( !get_int( hEvery, 1, 1440, "Start every (min)", &every)) return;
   if( 1440 % every && !everySuggest)
   {
      MessageBoxA( hMain, "Start every (min) must divide evenly into 1440 "
                   "(e.g. 5, 10, 15, 20, 30, 60, 120).", APP_TITLE, MB_ICONWARNING);
      return;
   }
   if( everyBad && everySuggest)
   {
      char m[200];
      snprintf( m, sizeof( m), 1440 % every ?
                "Start every (min) must divide evenly into 1440 (%d doesn't)."
                "\n\nUse every %d min instead?" :
                "The transmission is longer than the %d min start "
                "interval.\n\nUse every %d min instead?", every, everySuggest);
      int r = MessageBoxA( hMain, m, APP_TITLE, MB_YESNOCANCEL | MB_ICONWARNING);
      if( r == IDCANCEL) return;
      if( r == IDYES)
      {
         every = everySuggest;
         snprintf( m, sizeof( m), "%d", every);
         SetWindowTextA( hEvery, m);
      }
      if( 1440 % every) return;   // the Arduino can't use it
   }
   char code[32], crcs[8], msg[160];
   GetWindowTextA( hCode, code, sizeof( code));
   GetWindowTextA( hCrc, crcs, sizeof( crcs));
   GetWindowTextA( hMsg, msg, sizeof( msg));
   if( strlen( msg) > 127)
   {
      MessageBoxA( hMain, "The Arduino stores at most 127 characters of message text.",
                   APP_TITLE, MB_ICONWARNING);
      return;
   }

   Job *j = new_job( JOB_SEND);
   snprintf( j->set, sizeof( j->set),
             "carrier=%d symbol=%d every=%d invert=%d enable=%d code=%s crc=%s",
             carrier, symbol, every,
             SendMessageA( hInvert, BM_GETCHECK, 0, 0) == BST_CHECKED,
             SendMessageA( hEnable, BM_GETCHECK, 0, 0) == BST_CHECKED, code, crcs);
   snprintf( j->msg, sizeof( j->msg), "%s", msg);
   j->bits = dupstr( curBits);
   if( start_job( j)) SetWindowTextA( hArdResult, "Sending...");
}

static void select_combo( HWND h, const char *s)
{
   int i = (int) SendMessageA( h, CB_FINDSTRINGEXACT, -1, (LPARAM) s);
   if( i >= 0) SendMessageA( h, CB_SETCURSEL, i, 0);
}

#define GPS_GROUP "GPS (from the Arduino)"

// GPS model in the GPS group's title, from "gpsmod=.. gpsfw=.. gpssw=.. gpshw=.."
// (GET reply, or the Arduino's "GPS module:" log line).  '_' stands for space.
static void show_gps_module( const char *kv)
{
   char mod[32] = "", fw[32] = "", sw[40] = "", hw[16] = "", t[200];
   pr_get( kv, "mod", mod, sizeof( mod)) || pr_get( kv, "gpsmod", mod, sizeof( mod));
   pr_get( kv, "fw", fw, sizeof( fw)) || pr_get( kv, "gpsfw", fw, sizeof( fw));
   pr_get( kv, "sw", sw, sizeof( sw)) || pr_get( kv, "gpssw", sw, sizeof( sw));
   pr_get( kv, "hw", hw, sizeof( hw)) || pr_get( kv, "gpshw", hw, sizeof( hw));
   if( !strcmp( hw, "-")) return;                       // not known yet
   for( char *s = mod; *s; s++) if( *s == '_') *s = ' ';
   for( char *s = fw; *s; s++) if( *s == '_') *s = ' ';
   for( char *s = sw; *s; s++) if( *s == '_') *s = ' ';
   // u-blox hardware version -> generation
   const char *gen = !strcmp( hw, "00040007") ? "u-blox 6" : !strcmp( hw, "00070000") ? "u-blox 7" :
                     !strcmp( hw, "00080000") ? "u-blox M8" : !strcmp( hw, "000A0000") ? "u-blox M10" :
                     !strcmp( hw, "00190000") ? "u-blox 9" : "u-blox";
   int n = snprintf( t, sizeof( t), GPS_GROUP ":  %s", gen);
   if( mod[0] && strcmp( mod, "-")) n += snprintf( t + n, sizeof( t) - n, " %s", mod);
   // The G10A-F30 sends no model name: assume it for any M10 that doesn't
   else if( !strcmp( hw, "000A0000")) n += snprintf( t + n, sizeof( t) - n, " (G10A-F30)");
   snprintf( t + n, sizeof( t) - n, ",  firmware %s  (HW %s)",
             fw[0] && strcmp( fw, "-") ? fw : sw, hw);
   SetWindowTextA( hGrpGps, t);
}

static void apply_settings( ArdSettings *a)
{
   if( a->gpsinfo[0]) show_gps_module( a->gpsinfo);
   if( a->ver[0])
   {
      char t[160];
      snprintf( t, sizeof( t), WIN_TITLE "  -  connected to EbNautTx %s", a->ver);
      SetWindowTextA( hMain, t);
   }
   SetWindowTextA( hCarrier, a->carrier);
   SetWindowTextA( hPeriod, a->symbol);
   SetWindowTextA( hEvery, a->every);
   SendMessageA( hInvert, BM_SETCHECK, atoi( a->invert) ? BST_CHECKED : BST_UNCHECKED, 0);
   SendMessageA( hEnable, BM_SETCHECK, atoi( a->enable) ? BST_CHECKED : BST_UNCHECKED, 0);
   if( a->code[0]) select_combo( hCode, a->code);
   if( a->crc[0]) select_combo( hCrc, a->crc);
   ardCap = atoi( a->cap);
   if( a->msg[0]) SetWindowTextA( hMsg, a->msg);
   regenerate();

   char t[300];
   if( !atoi( a->valid) || !atoi( a->nbits))
      snprintf( t, sizeof( t), "Arduino has no valid message stored. "
                "Press Send to Arduino to load this one.");
   else if( curBits)
   {
      uint8_t packed[8192];
      int nb = pr_pack( curBits, packed, sizeof( packed));
      unsigned crc = nb > 0 ? pr_crc16( packed, nb) : 0;
      if( (int) strlen( curBits) == atoi( a->nbits) &&
          crc == (unsigned) strtoul( a->bcrc, NULL, 16))
         snprintf( t, sizeof( t), "Read OK. The Arduino's stored bits match this "
                   "message (%s bits).", a->nbits);
      else
         snprintf( t, sizeof( t), "Read OK, but the Arduino's stored bits (%s bits, "
                   "CRC %s) differ from this message. Press Send to Arduino to update.",
                   a->nbits, a->bcrc);
   }
   else
      snprintf( t, sizeof( t), "Read OK. Arduino holds %s bits.", a->nbits);
   SetWindowTextA( hArdResult, t);
}

// "5335.12345N" (NMEA ddmm.mmmm + hemisphere) -> signed decimal degrees.
static int nmea_deg( const char *s, int degdigits, double *out)
{
   size_t n = strlen( s);
   if( n < (size_t) degdigits + 3) return 0;
   char h = s[n - 1];
   char d[4] = { 0 };
   memcpy( d, s, degdigits);
   double v = atof( d) + atof( s + degdigits) / 60.0;
   if( h == 'S' || h == 'W') v = -v;
   else if( h != 'N' && h != 'E') return 0;
   *out = v;
   return 1;
}

static void maidenhead( double lat, double lon, char *loc)
{
   double x = lon + 180.0, y = lat + 90.0;
   loc[0] = 'A' + (int)( x / 20);  loc[1] = 'A' + (int)( y / 10);
   x = fmod( x, 20.0);             y = fmod( y, 10.0);
   loc[2] = '0' + (int)( x / 2);   loc[3] = '0' + (int)( y);
   x = fmod( x, 2.0);              y = fmod( y, 1.0);
   loc[4] = 'a' + (int)( x * 12);  loc[5] = 'a' + (int)( y * 24);
   // extended square: tenths of the subsquare (30" lon x 15" lat)
   x = fmod( x, 2.0 / 24);         y = fmod( y, 1.0 / 24);
   int ex = (int)( x * 120), ey = (int)( y * 240);
   loc[6] = '0' + (ex > 9 ? 9 : ex); loc[7] = '0' + (ey > 9 ? 9 : ey);
   loc[8] = 0;
}

static void show_gps( const char *c)
{
   char q[8] = "", sats[8] = "", hdop[12] = "", la[20] = "", lo[20] = "", alt[16] = "";
   if( !pr_get( c, "q", q, sizeof( q)))
   {
      SetWindowTextA( hGps1, "No GPS status (older sketch?)");
      SetWindowTextA( hGps2, "");
      return;
   }
   pr_get( c, "sats", sats, sizeof( sats));
   pr_get( c, "hdop", hdop, sizeof( hdop));
   pr_get( c, "lat", la, sizeof( la));
   pr_get( c, "lon", lo, sizeof( lo));
   pr_get( c, "alt", alt, sizeof( alt));

   static const char *qn[] = { "No fix", "GPS fix", "DGPS fix", "PPS fix", "RTK fix",
                               "RTK float", "Dead reckoning", "Manual", "Simulation" };
   int qi = atoi( q);
   char t[300];
   snprintf( t, sizeof( t), "%s   -   %s satellites   -   HDOP %s",
             qi >= 0 && qi <= 8 ? qn[qi] : "Fix", sats, hdop);
   SetWindowTextA( hGps1, t);

   double lat, lon;
   if( qi && nmea_deg( la, 2, &lat) && nmea_deg( lo, 3, &lon))
   {
      char loc[10];
      maidenhead( lat, lon, loc);
      snprintf( t, sizeof( t), "%.6f %c,  %.6f %c   -   locator %s   -   altitude %s m",
                fabs( lat), lat < 0 ? 'S' : 'N', fabs( lon), lon < 0 ? 'W' : 'E', loc,
                strcmp( alt, "-") ? alt : "?");
   }
   else
      snprintf( t, sizeof( t), "Position not available yet.");
   SetWindowTextA( hGps2, t);
}

static void show_status( const char *c)
{
   show_gps( c);
   char state[16] = "", utc[16] = "", gps[4] = "", tx[4] = "", sym[16] = "",
        nb[16] = "", en[4] = "", valid[4] = "", next[16] = "", step[16] = "";
   pr_get( c, "state", state, sizeof( state));
   pr_get( c, "utc", utc, sizeof( utc));
   pr_get( c, "gps", gps, sizeof( gps));
   pr_get( c, "tx", tx, sizeof( tx));
   pr_get( c, "sym", sym, sizeof( sym));
   pr_get( c, "nbits", nb, sizeof( nb));
   pr_get( c, "enable", en, sizeof( en));
   pr_get( c, "valid", valid, sizeof( valid));
   pr_get( c, "next", next, sizeof( next));
   pr_get( c, "step", step, sizeof( step));

   char t[300];
   if( !strcmp( state, "sync") && !atoi( gps))
      snprintf( t, sizeof( t), "Waiting for GPS fix  (TIMEPULSE stays off until then)");
   else if( !strcmp( state, "sync"))
      snprintf( t, sizeof( t), "GPS fix OK - locking to GPS (%s)",
                !strcmp( step, "pps") ? "timing the PPS" :
                !strcmp( step, "carrier") ? "starting carrier" : step);
   else if( atoi( tx))
      snprintf( t, sizeof( t), "%s UTC   TRANSMITTING   symbol %s of %s   GPS %s",
                utc, sym, nb, atoi( gps) ? "ok" : "LOST");
   else
      snprintf( t, sizeof( t), "%s UTC   Idle   GPS %s   %s", utc,
                atoi( gps) ? "ok" : "LOST",
                !atoi( valid) ? "no message loaded" :
                !atoi( en) ? "transmit disabled" : "");
   if( !atoi( tx) && !strcmp( state, "run") && atoi( valid) && atoi( en))
      snprintf( t + strlen( t), sizeof( t) - strlen( t), "next start %s UTC", next);
   SetWindowTextA( hArdStatus, t);
}

// --------------------------------------------------------------------------
//  GPS console
// --------------------------------------------------------------------------

static void console_add( const char *s)
{
   int len = GetWindowTextLengthA( hConsole);
   if( len > 120000)
   {
      SendMessageA( hConsole, EM_SETSEL, 0, 40000);
      SendMessageA( hConsole, EM_REPLACESEL, FALSE, (LPARAM) "");
      len = GetWindowTextLengthA( hConsole);
   }
   SendMessageA( hConsole, EM_SETSEL, len, len);
   SendMessageA( hConsole, EM_REPLACESEL, FALSE, (LPARAM) s);
}

static void console_note( const char *text)
{
   SYSTEMTIME st;
   GetLocalTime( &st);
   char b[700];
   snprintf( b, sizeof( b), "%02d:%02d:%02d.%03d  ..  %s\r\n", st.wHour, st.wMinute,
             st.wSecond, st.wMilliseconds, text);
   console_add( b);
}


// --------------------------------------------------------------------------
//  Window
// --------------------------------------------------------------------------

static HWND mk( const char *cls, const char *text, DWORD style, int id,
                DWORD exstyle)
{
   HWND h = CreateWindowExA( exstyle, cls, text, WS_CHILD | WS_VISIBLE | style,
                             0, 0, 10, 10, hMain, (HMENU)(INT_PTR) id,
                             GetModuleHandle( NULL), NULL);
   SendMessageA( h, WM_SETFONT, (WPARAM) fontUI, TRUE);
   return h;
}

static HWND lbl( const char *t) { return mk( "STATIC", t, 0, 0, 0); }

static void layout( int w, int h)
{
   int m = S(12), row = S(28), gap = S(6), bh = S(26);
   MoveWindow( hTab, m, S(6), w - 2*m, S(26), TRUE);
   int lw = S(95);
   int x2 = m + lw, cw = w - x2 - m;
   int y = S(40);

   // ---- Link budget page: two columns, then the explanation
   {
      int cy = S(40), colgap = S(12);
      int cwid = (w - 2*m - colgap) / 2;
      int lw2 = S(240), ew = S(80), gh = S(340);
      int xl = m, xr = m + cwid + colgap;
      MoveWindow( hCGrp1, xl, cy, cwid, gh, TRUE);
      MoveWindow( hCGrp3, xr, cy, cwid, gh, TRUE);
      HWND lab[4] = { hCL[0], hCL[1], hCL[2], hCL[3] };
      HWND ed[4] = { hCThresh, hCBw, hCMeas, hCMeasBw };
      for( int i = 0; i < 4; i++)
      {
         int x = (i < 2 ? xl : xr) + S(12), yy = cy + S(24) + (i % 2) * S(30);
         MoveWindow( lab[i], x, yy + S(4), lw2, S(20), TRUE);
         MoveWindow( ed[i], x + lw2, yy, ew, S(24), TRUE);
      }
      int oy = cy + S(90);
      MoveWindow( hCOut, xl + S(12), oy, cwid - S(24), gh - S(100), TRUE);
      MoveWindow( hCOut2, xr + S(12), oy, cwid - S(24), gh - S(100), TRUE);
      cy += gh + S(10);
      MoveWindow( hCGrp2, m, cy, w - 2*m, h - cy - m, TRUE);
      MoveWindow( hCNote, m + S(12), cy + S(22), w - 2*m - S(24), h - cy - m - S(30), TRUE);
   }

   // Message
   MoveWindow( hL[0], m, y + S(4), lw, S(20), TRUE);
   MoveWindow( hMsg, x2, y, cw, S(24), TRUE);
   y += row;
   MoveWindow( hHelp, x2, y, cw, S(32), TRUE);
   y += S(34);

   // Encoding + transmit settings
   int x = x2;
   MoveWindow( hL[1], m, y + S(4), lw, S(20), TRUE);
   MoveWindow( hCode, x, y, S(90), S(300), TRUE);           x += S(100);
   MoveWindow( hL[2], x, y + S(4), S(36), S(20), TRUE);     x += S(36);
   MoveWindow( hCrc, x, y, S(52), S(300), TRUE);            x += S(64);
   MoveWindow( hL[3], x, y + S(4), S(108), S(20), TRUE);    x += S(108);
   MoveWindow( hPeriod, x, y, S(44), S(24), TRUE);          x += S(56);
   MoveWindow( hL[4], x, y + S(4), S(76), S(20), TRUE);     x += S(76);
   MoveWindow( hCarrier, x, y, S(60), S(24), TRUE);         x += S(72);
   MoveWindow( hL[5], x, y + S(4), S(98), S(20), TRUE);     x += S(98);
   MoveWindow( hEvery, x, y, S(40), S(24), TRUE);
   y += row;
   MoveWindow( hInvert, x2, y, S(130), S(22), TRUE);
   MoveWindow( hEnable, x2 + S(140), y, S(150), S(22), TRUE);
   y += row;

   MoveWindow( hStatus, m, y, w - 2*m, S(20), TRUE);
   y += S(20);
   MoveWindow( hInfo, m, y, w - 2*m, S(34), TRUE);
   y += S(38);

   // Encoded bits
   MoveWindow( hL[6], m, y + S(4), S(100), S(20), TRUE);
   MoveWindow( hCopy, w - m - S(250), y, S(120), bh, TRUE);
   MoveWindow( hSave, w - m - S(120), y, S(120), bh, TRUE);
   y += S(30);
   MoveWindow( hOut, m, y, w - 2*m, S(84), TRUE);
   y += S(84) + S(10);

   // Arduino group
   int gy = y;
   y += S(20);
   x = m + S(10);
   MoveWindow( hL[7], x, y + S(4), S(32), S(20), TRUE);     x += S(34);
   MoveWindow( hPort, x, y, S(90), S(300), TRUE);           x += S(96);
   MoveWindow( hRefresh, x, y, S(64), bh, TRUE);            x += S(70);
   MoveWindow( hConnect, x, y, S(90), bh, TRUE);            x += S(110);
   MoveWindow( hRead, x, y, S(130), bh, TRUE);              x += S(136);
   MoveWindow( hSend, x, y, S(130), bh, TRUE);              x += S(136);
   MoveWindow( hStop, x, y, S(76), bh, TRUE);               x += S(82);
   MoveWindow( hSync, x, y, S(76), bh, TRUE);               x += S(82);
   MoveWindow( hPass, x, y, S(120), bh, TRUE);
   y += S(32);
   MoveWindow( hArdStatus, m + S(10), y, w - 2*m - S(20), S(20), TRUE);
   y += S(20);
   MoveWindow( hArdResult, m + S(10), y, w - 2*m - S(20), S(20), TRUE);
   y += S(26);
   MoveWindow( hGrpArd, m, gy, w - 2*m, y - gy, TRUE);
   y += S(8);

   // GPS status group
   gy = y;
   y += S(20);
   MoveWindow( hGps1, m + S(10), y, w - 2*m - S(20), S(20), TRUE);
   y += S(22);
   MoveWindow( hGps2, m + S(10), y, w - 2*m - S(20), S(20), TRUE);
   y += S(26);
   MoveWindow( hGrpGps, m, gy, w - 2*m, y - gy, TRUE);
   y += S(8);

   // Arduino log group
   gy = y;
   int clrw = S(64);
   MoveWindow( hClear, w - m - S(10) - clrw, y + S(14), clrw, bh, TRUE);
   y += S(44);
   int ch = h - m - S(10) - y;
   if( ch < S(40)) ch = S(40);
   MoveWindow( hConsole, m + S(10), y, w - 2*m - S(20), ch, TRUE);
   MoveWindow( hGrpLog, m, gy, w - 2*m, y + ch + S(8) - gy, TRUE);
   (void) gap;
}

static void set_connected( int c)
{
   SetWindowTextA( hConnect, c ? "Disconnect" : "Connect");
   EnableWindow( hPort, !c);
   EnableWindow( hRefresh, !c);
   set_job_ui( jobBusy);
   if( !c)
   {
      SetWindowTextA( hArdStatus, "Not connected.");
      SetWindowTextA( hMain, WIN_TITLE);
      SetWindowTextA( hGrpGps, GPS_GROUP);
      SetWindowTextA( hGps1, "Not connected.");
      SetWindowTextA( hGps2, "");
      ardCap = 0;
      update_info();
   }
}

static void do_connect( void)
{
   if( hCom != INVALID_HANDLE_VALUE)
   {
      close_port();
      set_connected( 0);
      SetWindowTextA( hArdResult, "Disconnected.");
      return;
   }
   char port[32];
   GetWindowTextA( hPort, port, sizeof( port));
   if( !port[0]) { SetWindowTextA( hArdResult, "No COM port selected."); return; }
   char err[200];
   if( !open_port( port, err, sizeof( err)))
   {
      SetWindowTextA( hArdResult, err);
      return;
   }
   set_connected( 1);
   SetWindowTextA( hArdStatus, "Connected - waiting for status...");
   SetWindowTextA( hArdResult, "Reading settings...");
   Job *j = new_job( JOB_READ);
   j->arg = 1;
   start_job( j);
}

static LRESULT CALLBACK wndproc( HWND hw, UINT msg, WPARAM wp, LPARAM lp)
{
   switch( msg)
   {
      case WM_CREATE:
      {
         hMain = hw;
         INITCOMMONCONTROLSEX icc = { sizeof( icc), ICC_TAB_CLASSES };
         InitCommonControlsEx( &icc);
         hTab = mk( WC_TABCONTROLA, "", WS_TABSTOP | WS_CLIPSIBLINGS, ID_TAB, 0);
         TCITEMA ti;
         memset( &ti, 0, sizeof( ti));
         ti.mask = TCIF_TEXT;
         ti.pszText = (char *) "Encoder and Arduino";
         SendMessageA( hTab, TCM_INSERTITEMA, 0, (LPARAM) &ti);
         ti.pszText = (char *) "Link budget";
         SendMessageA( hTab, TCM_INSERTITEMA, 1, (LPARAM) &ti);
         hL[0] = lbl( "Message:");
         hMsg = mk( "EDIT", "", WS_TABSTOP | ES_AUTOHSCROLL | ES_UPPERCASE,
                    ID_MSG, WS_EX_CLIENTEDGE);
         SendMessageA( hMsg, EM_LIMITTEXT, EB_MAX_CHARS, 0);
         hHelp = mk( "STATIC",
            "Allowed: A-Z 0-9 space and  * + , - . / : ; ! = & ? @ _   "
            "(lower case is sent as upper case).  The message length sets N.",
            0, 0, 0);

         hL[1] = lbl( "Code:");
         hCode = mk( "COMBOBOX", "", WS_TABSTOP | WS_VSCROLL | CBS_DROPDOWNLIST,
                     ID_CODE, 0);
         int sel = 0;
         for( int i = 0; i < eb_alias_count(); i++)
         {
            SendMessageA( hCode, CB_ADDSTRING, 0, (LPARAM) eb_alias_name( i));
            if( !strcmp( eb_alias_name( i), "8K19A")) sel = i;
         }
         SendMessageA( hCode, CB_SETCURSEL, sel, 0);

         hL[2] = lbl( "CRC:");
         hCrc = mk( "COMBOBOX", "", WS_TABSTOP | WS_VSCROLL | CBS_DROPDOWNLIST,
                    ID_CRC, 0);
         for( int i = EB_CRC_MIN; i <= EB_CRC_MAX; i++)
         {
            char b[8]; snprintf( b, sizeof( b), "%d", i);
            SendMessageA( hCrc, CB_ADDSTRING, 0, (LPARAM) b);
         }
         SendMessageA( hCrc, CB_SETCURSEL, 16 - EB_CRC_MIN, 0);

         hL[3] = lbl( "Symbol period (s):");
         hPeriod = mk( "EDIT", "2", WS_TABSTOP | ES_AUTOHSCROLL, ID_PERIOD,
                       WS_EX_CLIENTEDGE);
         hL[4] = lbl( "Carrier (Hz):");
         hCarrier = mk( "EDIT", "2000", WS_TABSTOP | ES_AUTOHSCROLL | ES_NUMBER,
                        ID_CARRIER, WS_EX_CLIENTEDGE);
         hL[5] = lbl( "Start every (min):");
         hEvery = mk( "EDIT", "30", WS_TABSTOP | ES_AUTOHSCROLL | ES_NUMBER,
                      ID_EVERY, WS_EX_CLIENTEDGE);
         hInvert = mk( "BUTTON", "Invert data", WS_TABSTOP | BS_AUTOCHECKBOX,
                       ID_INVERT, 0);
         hEnable = mk( "BUTTON", "Transmit enabled", WS_TABSTOP | BS_AUTOCHECKBOX,
                       ID_ENABLE, 0);
         SendMessageA( hEnable, BM_SETCHECK, BST_CHECKED, 0);

         hStatus = mk( "STATIC", "", SS_LEFTNOWORDWRAP, 0, 0);
         hInfo = mk( "STATIC", "", 0, 0, 0);

         hL[6] = lbl( "Encoded bits:");
         hOut = mk( "EDIT", "", WS_TABSTOP | WS_VSCROLL | ES_MULTILINE |
                    ES_READONLY, ID_OUT, WS_EX_CLIENTEDGE);
         SendMessageA( hOut, WM_SETFONT, (WPARAM) fontMono, TRUE);
         hCopy = mk( "BUTTON", "&Copy bits", WS_TABSTOP | BS_PUSHBUTTON, ID_COPY, 0);
         hSave = mk( "BUTTON", "Save as .&txt...", WS_TABSTOP | BS_PUSHBUTTON,
                     ID_SAVE, 0);

         hGrpArd = mk( "BUTTON", "Arduino (EbNautTx)", BS_GROUPBOX, 0, 0);
         hL[7] = lbl( "Port:");
         hPort = mk( "COMBOBOX", "", WS_TABSTOP | WS_VSCROLL | CBS_DROPDOWNLIST,
                     ID_PORT, 0);
         hRefresh = mk( "BUTTON", "Refresh", WS_TABSTOP | BS_PUSHBUTTON, ID_REFRESH, 0);
         hConnect = mk( "BUTTON", "Connect", WS_TABSTOP | BS_PUSHBUTTON, ID_CONNECT, 0);
         hRead = mk( "BUTTON", "&Read from Arduino", WS_TABSTOP | BS_PUSHBUTTON,
                     ID_READ, 0);
         hSend = mk( "BUTTON", "Se&nd to Arduino", WS_TABSTOP | BS_PUSHBUTTON,
                     ID_SEND, 0);
         hStop = mk( "BUTTON", "Stop TX", WS_TABSTOP | BS_PUSHBUTTON, ID_STOP, 0);
         hSync = mk( "BUTTON", "Resync", WS_TABSTOP | BS_PUSHBUTTON, ID_SYNC, 0);
         hPass = mk( "BUTTON", "GPS passthrough", WS_TABSTOP | BS_PUSHBUTTON, ID_PASS, 0);
         hArdStatus = mk( "STATIC", "Not connected.", SS_LEFTNOWORDWRAP, 0, 0);
         SendMessageA( hArdStatus, WM_SETFONT, (WPARAM) fontBold, TRUE);
         hArdResult = mk( "STATIC", "", SS_LEFTNOWORDWRAP, 0, 0);

         hGrpGps = mk( "BUTTON", GPS_GROUP, BS_GROUPBOX, 0, 0);
         hGps1 = mk( "STATIC", "Not connected.", SS_LEFTNOWORDWRAP, 0, 0);
         SendMessageA( hGps1, WM_SETFONT, (WPARAM) fontBold, TRUE);
         hGps2 = mk( "STATIC", "", SS_LEFTNOWORDWRAP, 0, 0);
         hGrpLog = mk( "BUTTON", "Arduino log", BS_GROUPBOX, 0, 0);
         hClear = mk( "BUTTON", "Clear", WS_TABSTOP | BS_PUSHBUTTON, ID_CLEAR, 0);
         hConsole = mk( "EDIT", "", WS_VSCROLL | WS_HSCROLL | ES_MULTILINE |
                        ES_READONLY | ES_AUTOVSCROLL | ES_AUTOHSCROLL,
                        ID_CONSOLE, WS_EX_CLIENTEDGE);
         SendMessageA( hConsole, WM_SETFONT, (WPARAM) fontMono, TRUE);
         SendMessageA( hConsole, EM_LIMITTEXT, 0, 0);

         // Link budget page
         hCGrp1 = mk( "BUTTON", "Required S/N  (message, code, CRC and symbol period from "
                      "the Encoder tab)", BS_GROUPBOX, 0, 0);
         hCGrp3 = mk( "BUTTON", "From a measured S/N", BS_GROUPBOX, 0, 0);
         hCL[0] = lbl( "Decoder threshold Eb/N0 (dB):");
         hCThresh = mk( "EDIT", "2.0", WS_TABSTOP | ES_AUTOHSCROLL, ID_CTHRESH, WS_EX_CLIENTEDGE);
         hCL[1] = lbl( "Required S/N also in bandwidth (Hz):");
         hCBw = mk( "EDIT", "2500", WS_TABSTOP | ES_AUTOHSCROLL, ID_CBW, WS_EX_CLIENTEDGE);
         hCL[2] = lbl( "Measured carrier S/N (dB):");
         hCMeas = mk( "EDIT", "", WS_TABSTOP | ES_AUTOHSCROLL, ID_CMEAS, WS_EX_CLIENTEDGE);
         hCL[3] = lbl( "Measured in bandwidth (Hz):");
         hCMeasBw = mk( "EDIT", "1", WS_TABSTOP | ES_AUTOHSCROLL, ID_CMEASBW, WS_EX_CLIENTEDGE);
         hCOut = mk( "EDIT", "", WS_VSCROLL | ES_MULTILINE | ES_READONLY, 0, WS_EX_CLIENTEDGE);
         SendMessageA( hCOut, WM_SETFONT, (WPARAM) fontMono, TRUE);
         hCOut2 = mk( "EDIT", "", WS_VSCROLL | ES_MULTILINE | ES_READONLY, 0, WS_EX_CLIENTEDGE);
         SendMessageA( hCOut2, WM_SETFONT, (WPARAM) fontMono, TRUE);
         hCGrp2 = mk( "BUTTON", "How it is worked out", BS_GROUPBOX, 0, 0);
         hCNote = mk( "STATIC",
            "EbNaut is BPSK on the whole carrier, so all the carrier power S goes into the "
            "message:  Eb = S x T / Nb, so  Eb/N0 = S/N0 + 10 log10(T / Nb).  "
            "S/N0 is the carrier S/N in 1 Hz:  S/N0 = S/N in B Hz + 10 log10(B).  "
            "Turned round:  S/N needed in 1 Hz = threshold - 10 log10(T / Nb).\n\n"
            "The threshold is the one figure the sums can't give you. The theoretical floor "
            "for a rate 1/8 code is about -1 dB Eb/N0; long-constraint EbNaut codes are "
            "reported to need roughly +1 to +3 dB for about 50% decode success (not checked "
            "here), and real setups lose a dB or two more to phase noise, timing and frequency "
            "search. Measure your own: decode at known S/N levels and note where decodes start "
            "failing.\n\n"
            "Measured S/N from OpticalBeaconRx: enter it with the bandwidth it is quoted in, "
            "e.g. 7.2 dB in 1 Hz, or 25.0 dB in 0.0167 Hz (16.7 mHz).", 0, 0, 0);

         list_ports();
         set_connected( 0);
         regenerate();
         show_page( 0);
         SetFocus( hMsg);
         return 0;
      }

      case WM_SIZE:
         layout( LOWORD( lp), HIWORD( lp));
         return 0;

      case WM_NOTIFY:
         if( ((NMHDR *) lp)->hwndFrom == hTab && ((NMHDR *) lp)->code == TCN_SELCHANGE)
         {
            show_page( (int) SendMessageA( hTab, TCM_GETCURSEL, 0, 0));
            calc_update();
         }
         return 0;

      case WM_GETMINMAXINFO:
      {
         MINMAXINFO *mm = (MINMAXINFO *) lp;
         mm->ptMinTrackSize.x = S(980);
         mm->ptMinTrackSize.y = S(640);
         return 0;
      }

      case WM_CTLCOLOREDIT:
         if( (HWND) lp == hEvery && everyBad)
         {
            if( !warnBrush) warnBrush = CreateSolidBrush( RGB( 255, 200, 200));
            SetTextColor( (HDC) wp, RGB( 160, 0, 0));
            SetBkColor( (HDC) wp, RGB( 255, 200, 200));
            return (LRESULT) warnBrush;
         }
         break;

      case WM_CTLCOLORSTATIC:
         if( (HWND) lp == hInfo && everyBad)
         {
            SetTextColor( (HDC) wp, RGB( 200, 0, 0));
            SetBkMode( (HDC) wp, TRANSPARENT);
            return (LRESULT) GetSysColorBrush( COLOR_BTNFACE);
         }
         if( (HWND) lp == hHelp)
         {
            SetTextColor( (HDC) wp, GetSysColor( COLOR_GRAYTEXT));
            SetBkMode( (HDC) wp, TRANSPARENT);
            return (LRESULT) GetSysColorBrush( COLOR_BTNFACE);
         }
         if( (HWND) lp == hOut || (HWND) lp == hConsole || (HWND) lp == hCOut ||
             (HWND) lp == hCOut2)
         {
            SetTextColor( (HDC) wp, GetSysColor( COLOR_WINDOWTEXT));
            SetBkColor( (HDC) wp, GetSysColor( COLOR_WINDOW));
            return (LRESULT) GetSysColorBrush( COLOR_WINDOW);
         }
         break;

      case WM_COMMAND:
      {
         int id = LOWORD( wp), code = HIWORD( wp);
         if( id == ID_MSG && code == EN_CHANGE) regenerate();
         else if( (id == ID_CODE || id == ID_CRC) && code == CBN_SELCHANGE)
            regenerate();
         else if( (id == ID_PERIOD || id == ID_EVERY) && code == EN_CHANGE) update_info();
         else if( (id == ID_CTHRESH || id == ID_CBW || id == ID_CMEAS || id == ID_CMEASBW)
                  && code == EN_CHANGE) calc_update();
         else if( id == ID_COPY) copy_bits();
         else if( id == ID_SAVE) save_bits();
         else if( id == ID_REFRESH) list_ports();
         else if( id == ID_CONNECT) do_connect();
         else if( id == ID_READ)
         {
            if( start_job( new_job( JOB_READ)))
               SetWindowTextA( hArdResult, "Reading settings...");
         }
         else if( id == ID_SEND) do_send();
         else if( id == ID_STOP)
         {
            if( start_job( new_job( JOB_STOP)))
            {
               SendMessageA( hEnable, BM_SETCHECK, BST_UNCHECKED, 0);
               SetWindowTextA( hArdResult, "Stopping...");
            }
         }
         else if( id == ID_SYNC)
         {
            if( MessageBoxA( hw, "Re-lock the Arduino to the GPS?  The carrier "
                             "stops for a few seconds while it does.", APP_TITLE,
                             MB_OKCANCEL | MB_ICONQUESTION) == IDOK)
               start_job( new_job( JOB_SYNC));
         }
         else if( id == ID_PASS)
         {
            if( MessageBoxA( hw, "Put the Arduino in GPS passthrough mode?\n\n"
                             "It stops transmitting, sets TIMEPULSE to 1 PPS and acts as a "
                             "plain GPS on this COM port (for OpticalBeaconRx). This app "
                             "releases the port. The mode is kept after power-off; click "
                             "Connect here again to go back to transmitting.", APP_TITLE,
                             MB_OKCANCEL | MB_ICONQUESTION) == IDOK &&
                start_job( new_job( JOB_PASS)))
               SetWindowTextA( hArdResult, "Switching to GPS passthrough...");
         }
         else if( id == ID_CLEAR) SetWindowTextA( hConsole, "");
         return 0;
      }

      case WM_APP_STATUS:
         show_status( (char *) lp);
         free( (void *) lp);
         return 0;

      case WM_APP_LOG:
         if( !strncmp( (char *) lp, "GPS module: ", 12))
         {
            if( strstr( (char *) lp, "no reply"))
               SetWindowTextA( hGrpGps, GPS_GROUP ":  model unknown (no reply to MON-VER, not a u-blox?)");
            else show_gps_module( (char *) lp + 12);
         }
         console_note( (char *) lp);
         free( (void *) lp);
         return 0;

      case WM_APP_PROGRESS:
         SetWindowTextA( hArdResult, (char *) lp);
         free( (void *) lp);
         return 0;

      case WM_APP_SETTINGS:
         apply_settings( (ArdSettings *) lp);
         free( (void *) lp);
         return 0;

      case WM_APP_JOBDONE:
      {
         char *s = (char *) lp;
         // A read posts its own detailed result via WM_APP_SETTINGS.
         if( !wp || !strstr( s, "Settings read")) SetWindowTextA( hArdResult, s);
         free( s);
         InterlockedExchange( &jobBusy, 0);
         if( InterlockedExchange( &passDone, 0))
         {
            close_port();                 // free the port for the receive software
            set_connected( 0);
            SetWindowTextA( hArdStatus, "Arduino in GPS passthrough mode (port released).");
         }
         set_job_ui( 0);
         return 0;
      }

      case WM_APP_DISCONN:
         close_port();
         set_connected( 0);
         SetWindowTextA( hArdResult, "Connection lost (Arduino unplugged?).");
         return 0;

      case WM_CLOSE:
         close_port();
         DestroyWindow( hw);
         return 0;

      case WM_DESTROY:
         PostQuitMessage( 0);
         return 0;
   }
   return DefWindowProcA( hw, msg, wp, lp);
}

int WINAPI WinMain( HINSTANCE hi, HINSTANCE hp, LPSTR cmd, int show)
{
   (void) hp; (void) cmd;

   HMODULE u32 = GetModuleHandleA( "user32.dll");
   typedef BOOL (WINAPI *SPDA)( void);
   SPDA spda = (SPDA) GetProcAddress( u32, "SetProcessDPIAware");
   if( spda) spda();

   HDC sdc = GetDC( NULL);
   dpi = GetDeviceCaps( sdc, LOGPIXELSY);
   ReleaseDC( NULL, sdc);

   InitializeCriticalSection( &csReply);
   evReply = CreateEventA( NULL, TRUE, FALSE, NULL);
   expSeq = -1;

   fontUI = CreateFontA( -MulDiv( 9, dpi, 72), 0, 0, 0, FW_NORMAL, 0, 0, 0,
                         DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, 0, "Segoe UI");
   fontBold = CreateFontA( -MulDiv( 9, dpi, 72), 0, 0, 0, FW_SEMIBOLD, 0, 0, 0,
                           DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, 0, "Segoe UI");
   fontMono = CreateFontA( -MulDiv( 9, dpi, 72), 0, 0, 0, FW_NORMAL, 0, 0, 0,
                           DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY,
                           FIXED_PITCH, "Consolas");

   WNDCLASSA wc;
   memset( &wc, 0, sizeof( wc));
   wc.lpfnWndProc = wndproc;
   wc.hInstance = hi;
   wc.hCursor = LoadCursor( NULL, IDC_ARROW);
   wc.hIcon = LoadIcon( NULL, IDI_APPLICATION);
   wc.hbrBackground = (HBRUSH)(COLOR_BTNFACE + 1);
   wc.lpszClassName = "EbNautBitsWnd";
   RegisterClassA( &wc);

   HWND hw = CreateWindowExA( 0, wc.lpszClassName,
                              WIN_TITLE,
                              WS_OVERLAPPEDWINDOW, CW_USEDEFAULT, CW_USEDEFAULT,
                              S(1010), S(820), NULL, NULL, hi, NULL);
   ShowWindow( hw, show);
   UpdateWindow( hw);

   MSG m;
   while( GetMessageA( &m, NULL, 0, 0) > 0)
   {
      if( IsDialogMessageA( hw, &m)) continue;
      TranslateMessage( &m);
      DispatchMessageA( &m);
   }
   return 0;
}
