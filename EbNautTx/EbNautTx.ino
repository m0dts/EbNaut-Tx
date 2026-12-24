/*
  EbNautTx.ino  v3 - GPS-locked EbNaut BPSK transmitter for Arduino Uno /
                     Nano (ATmega328P, 16 MHz) and a u-blox GPS (NEO-6/7/M8/M10).

  What it does
  ------------
  1. Configures the GPS with UBX commands but leaves its NMEA output as it
     is (1 Hz, RMC on).  UTC and fix status come from the RMC sentence.
     NMEA is not passed on to the USB port.
  2. Sets CFG-TP5 to 1 PPS, times the PPS edges on D5 (to ~1 ms), and
     labels each second with UTC from RMC.  TIMEPULSE is set to
     give no output at all until the GPS has a fix, for both the PPS and
     the carrier; if the fix is lost the carrier stops, the transmission in
     progress is abandoned and the Arduino re-locks when the fix returns.
  3. Sets CFG-TP5 to the carrier (50% duty, rising edges aligned to the top
     of each UTC second) and clocks Timer1 from that carrier, so it counts
     exactly <carrier> edges per GPS second and never drifts.
  4. Just before each UTC second, a Timer1 interrupt works out the next
     EbNaut bit, waits for the carrier edge at the second and sets the MOD
     pin, so the XOR output flips phase cleanly on a carrier edge.
  5. Starts the message at second 0 of every UTC minute divisible by
     <every>, one bit per <symbol> seconds, while transmit is enabled.

  Settings and the encoded message live in EEPROM and are set from the PC
  with EbNaut Bits (EbNautBits.exe) over the USB serial port, 9600 baud.
  Up to 6912 bits fit (e.g. 138 characters with 8K19A, CRC 16).

  Wiring (Uno / Nano)
  -------------------
    GPS TX         -> D8   (SoftwareSerial RX)
    GPS RX         <- D9   (SoftwareSerial TX; use a divider for 3.3 V GPS)
    GPS TIMEPULSE  -> D5   (T1: Timer1 counts it - the PPS while locking,
                            then the carrier; must be D5)
                   -> XOR input A
    D3             -> XOR input B          MOD: 0 = carrier, 1 = inverted
                                           (idle high: with no carrier the
                                           XOR output is high, LED off)
    D2             -> transmit enable, high while a message is being sent
    XOR output     -> your LED / optical driver
    D4, D6, D7     -> optional status LEDs, each through 1k to GND:
                      D4 GPS lock, D6 carrier on, D7 modulation on

  D3 and D2 change together, about 1 us after a carrier rising edge, at
  the UTC second to within about 1 ms (set from the PPS timing at lock).

  TIMEPULSE is 3.3 V: use a 74HCT86 if the XOR runs at 5 V, or a 3.3 V XOR
  such as 74LVC1G86.  A plain 74HC86 at 5 V may not see 3.3 V as high.

  Serial protocol (9600 8N1, lines end in \n)
  ---------------------------------------------
  9600 because SoftwareSerial holds interrupts off for ~1 ms per GPS byte;
  at 9600 the USB UART's buffer covers that, so PC commands aren't lost.

  ---------------------------------------------
  PC -> Arduino:   $<seq> <COMMAND> <args>*<cs>
  Arduino -> PC:   $<seq> OK <data>*<cs>   or   $<seq> ERR <reason>*<cs>
  <cs> is the NMEA-style XOR of the characters between '$' and '*', in hex.
  The '$', <seq> and *<cs> are optional, so you can type commands by hand
  in the Serial Monitor, e.g.  GET   or   SET enable=0

    VER                      firmware version
    GET                      all settings
    SET key=value ...        carrier symbol every invert enable code crc
    MSG?  /  MSG <text>      read / store the message text (for display)
    BB <nbits>               begin loading encoded bits
    BW <byteoffset> <hex>    write up to 32 bytes of packed bits (MSB first)
    BE <crc16 hex>           finish loading, checked with CRC-16/CCITT-FALSE
    STOP                     abort the transmission in progress
    SYNC                     re-lock to the GPS
    PASS                     GPS passthrough mode (see below)

  GPS passthrough mode
  --------------------
  After PASS the Arduino stops transmitting (D2 low, D3 idle), sets TIMEPULSE
  to 1 PPS (100 ms, at the UTC second, only with a fix) and becomes a plain
  GPS on the USB port: every GPS byte is copied to USB unchanged and every
  PC byte is copied to the GPS, at 9600.  No $ST / $LOG / replies, so
  receive software can use it like a stand-alone GPS.  The 1 PPS is on
  TIMEPULSE and, as D3 is low, on the XOR output too.  The mode is kept in
  EEPROM across power cycles.
  It is also cancelled if that line arrives while the Arduino is starting up
  (boards that reset when the port opens).
  To leave it, send the line  $PEBN,EXIT  (EbNaut Bits does this when it
  connects) or EXIT; the Arduino then re-locks and transmits as before.
  Note: SoftwareSerial can't receive while it sends, so a GPS sentence
  can be lost (bad checksum) while the PC is sending a command to the GPS.

  Unsolicited lines: $LOG <text> and, once a second, $ST ... with the
  transmitter state and GPS status from GGA: q= fix quality (0 = none),
  sats=, hdop=, lat= (ddmm.mmmmN), lon= (dddmm.mmmmE), alt= (m); '-' when
  not known.
*/

#include <SoftwareSerial.h>
#include <avr/eeprom.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

#define FW_VERSION "3.5"

// ------------------------------ Pins --------------------------------------

const uint8_t PIN_GPS_RX = 8;   // Arduino receives GPS data here
const uint8_t PIN_GPS_TX = 9;   // Arduino sends UBX commands here
// Optional status LEDs (pin -> resistor -> LED -> GND, on = high)
const uint8_t PIN_LED_GPS  = 4; // GPS has a fix (passthrough: follows the 1 PPS)
const uint8_t PIN_LED_CARR = 6; // locked, plain carrier (off while a message is sent)
const uint8_t PIN_LED_MOD  = 7; // a message is being sent (same as D2)
// D3 (PD3) = MOD output, D2 (PD2) = transmit enable: written together in
// the ISR as one port D write.  D5 (T1) is fixed by the Timer1 hardware.
#define MOD_BIT  _BV( PD3)
// Not transmitting: MOD high, enable low.  With TIMEPULSE low (no carrier)
// the XOR output is then high, which leaves the LED off.
#define IDLE_OUT MOD_BIT
#define SET_IDLE() (PORTD = (PORTD & ~(MOD_BIT | EN_BIT)) | IDLE_OUT)
#define EN_BIT   _BV( PD2)
const uint32_t GPS_BAUD = 9600; // GPS UART speed used (u-blox 6/7/M8 default)
const uint32_t GPS_BAUD_ALT = 38400;  // u-blox M10 default (G10A-F30): switched to GPS_BAUD

// ------------------------------ EEPROM ------------------------------------

#define EE_MAGIC     0     // 'E' 'B' version
#define EE_PASS      3     // u8: 1 = start in GPS passthrough mode
#define EE_CARRIER   4     // u32
#define EE_SYMBOL    8     // u16
#define EE_EVERY    10     // u16
#define EE_INVERT   12     // u8
#define EE_ENABLE   13     // u8
#define EE_NBITS    14     // u16
#define EE_BCRC     16     // u16
#define EE_CRCLEN   18     // u8
#define EE_VALID    19     // u8
#define EE_CODE     20     // char[12]
#define EE_MSG      32     // char[128]
#define EE_BITS    160     // packed bits to the end of EEPROM
#define BITS_BYTES ((uint16_t)(E2END + 1 - EE_BITS))
#define BITS_CAP   ((uint16_t)(BITS_BYTES * 8UL > 65535UL ? 65535U : BITS_BYTES * 8U))

// ------------------------------ Settings ----------------------------------

volatile uint32_t carrierHz;
volatile uint16_t symbolSec;
volatile uint16_t everyMin;
volatile uint32_t startPeriodS;
volatile bool     invertData;
volatile bool     txEnable;
volatile bool     msgValid;
volatile uint16_t nBits;
uint16_t bitsCrc;
uint8_t  crcLen;
char     codeName[12];

uint16_t pendingBits;            // during BB .. BE
bool passReq;                    // enter GPS passthrough mode

static void loadSettings( void)
{
   if( eeprom_read_byte( (uint8_t *) EE_MAGIC) != 'E' ||
       eeprom_read_byte( (uint8_t *) EE_MAGIC + 1) != 'B' ||
       eeprom_read_byte( (uint8_t *) EE_MAGIC + 2) != 2)
   {
      eeprom_update_dword( (uint32_t *) EE_CARRIER, 2000);
      eeprom_update_word( (uint16_t *) EE_SYMBOL, 2);
      eeprom_update_word( (uint16_t *) EE_EVERY, 30);
      eeprom_update_byte( (uint8_t *) EE_INVERT, 0);
      eeprom_update_byte( (uint8_t *) EE_ENABLE, 1);
      eeprom_update_word( (uint16_t *) EE_NBITS, 0);
      eeprom_update_word( (uint16_t *) EE_BCRC, 0xffff);
      eeprom_update_byte( (uint8_t *) EE_CRCLEN, 16);
      eeprom_update_byte( (uint8_t *) EE_VALID, 0);
      eeprom_update_block( "8K19A", (void *) EE_CODE, 6);
      eeprom_update_byte( (uint8_t *) EE_MSG, 0);
      eeprom_update_byte( (uint8_t *) EE_MAGIC, 'E');
      eeprom_update_byte( (uint8_t *) EE_MAGIC + 1, 'B');
      eeprom_update_byte( (uint8_t *) EE_MAGIC + 2, 2);
   }
   carrierHz  = eeprom_read_dword( (uint32_t *) EE_CARRIER);
   symbolSec  = eeprom_read_word( (uint16_t *) EE_SYMBOL);
   everyMin   = eeprom_read_word( (uint16_t *) EE_EVERY);
   invertData = eeprom_read_byte( (uint8_t *) EE_INVERT);
   txEnable   = eeprom_read_byte( (uint8_t *) EE_ENABLE);
   nBits      = eeprom_read_word( (uint16_t *) EE_NBITS);
   bitsCrc    = eeprom_read_word( (uint16_t *) EE_BCRC);
   crcLen     = eeprom_read_byte( (uint8_t *) EE_CRCLEN);
   msgValid   = eeprom_read_byte( (uint8_t *) EE_VALID) == 1 && nBits > 0 &&
                nBits <= BITS_CAP;
   eeprom_read_block( codeName, (void *) EE_CODE, 12);
   codeName[11] = 0;
   passReq    = eeprom_read_byte( (uint8_t *) EE_PASS) == 1;

   if( carrierHz < 2 || carrierHz > 65536UL) carrierHz = 2000;
   if( symbolSec < 1 || symbolSec > 3600) symbolSec = 2;
   if( everyMin < 1 || 1440 % everyMin) everyMin = 30;
   startPeriodS = (uint32_t) everyMin * 60;
}

// ---------------------------- Output lines --------------------------------

char out[272];                   // content between '$' and '*'

static void emit( void)
{
   static const char hx[] = "0123456789ABCDEF";
   uint8_t cs = 0;
   for( char *q = out; *q; q++) cs ^= (uint8_t) *q;
   Serial.write( '$');
   Serial.write( out);
   Serial.write( '*');
   Serial.write( hx[cs >> 4]);
   Serial.write( hx[cs & 15]);
   Serial.write( "\r\n");
}

static void logP( const char *fmt, ...)      // fmt in PROGMEM
{
   va_list ap;
   va_start( ap, fmt);
   strcpy_P( out, PSTR( "LOG "));
   vsnprintf_P( out + 4, sizeof( out) - 4, fmt, ap);
   va_end( ap);
   emit();
}
#define LOG( f, ...) logP( PSTR( f), ##__VA_ARGS__)

// ------------------------------ GPS link ----------------------------------

SoftwareSerial gps( PIN_GPS_RX, PIN_GPS_TX);

static void gpsWrite( uint8_t c) { gps.write( c); }

struct UbxMsg {
   uint8_t cls, id;
   uint16_t len;
   uint8_t buf[24];
} rx;

static void ubxSend( uint8_t cls, uint8_t id, const uint8_t *p, uint16_t len)
{
   uint8_t ca = 0, cb = 0;
   uint8_t hdr[4] = { cls, id, (uint8_t)(len & 0xff), (uint8_t)(len >> 8) };
   gpsWrite( 0xB5); gpsWrite( 0x62);
   for( uint8_t i = 0; i < 4; i++) { gpsWrite( hdr[i]); ca += hdr[i]; cb += ca; }
   for( uint16_t i = 0; i < len; i++) { gpsWrite( p[i]); ca += p[i]; cb += ca; }
   gpsWrite( ca); gpsWrite( cb);
}

// GPS identity from UBX MON-VER: software and hardware version, and the
// "MOD=" (module) and "FWVER=" extensions where the GPS sends them (u-blox 8+).
// Strings, spaces replaced by '_' so they fit key=value replies.
char gpsSw[24], gpsHw[12], gpsMod[16], gpsFw[20];
bool gpsInfo;                    // MON-VER received

static void copyField( char *dst, uint8_t n, const char *src)
{
   uint8_t i = 0;
   for( ; i < n - 1 && src[i]; i++) dst[i] = src[i] == ' ' ? '_' : src[i];
   dst[i] = 0;
}

// One payload byte i of MON-VER: swVersion[30], hwVersion[10], extension[30]...
static void monVerByte( uint16_t i, uint8_t c)
{
   static char f[31];
   if( i == 0) gpsMod[0] = gpsFw[0] = 0;
   uint16_t k = i < 30 ? i : i < 40 ? i - 30 : (i - 40) % 30;
   f[k] = c;
   bool end = i == 29 || i == 39 || (i >= 40 && k == 29);
   if( !end) return;
   f[k + 1] = 0;
   if( i == 29) copyField( gpsSw, sizeof( gpsSw), f);
   else if( i == 39) copyField( gpsHw, sizeof( gpsHw), f);
   else if( !strncmp_P( f, PSTR( "MOD="), 4)) copyField( gpsMod, sizeof( gpsMod), f + 4);
   else if( !strncmp_P( f, PSTR( "FWVER="), 6)) copyField( gpsFw, sizeof( gpsFw), f + 6);
}

// Feed one byte; returns true when a complete, valid UBX message is in rx.
static bool ubxFeed( uint8_t c)
{
   static uint8_t st = 0, ca, cb;
   static uint16_t idx;
   switch( st)
   {
      case 0: if( c == 0xB5) st = 1; break;
      case 1: st = c == 0x62 ? 2 : (c == 0xB5 ? 1 : 0); break;
      case 2: rx.cls = c; ca = c; cb = ca; st = 3; break;
      case 3: rx.id = c; ca += c; cb += ca; st = 4; break;
      case 4: rx.len = c; ca += c; cb += ca; st = 5; break;
      case 5: rx.len |= (uint16_t) c << 8; ca += c; cb += ca; idx = 0;
              st = rx.len > 1024 ? 0 : (rx.len ? 6 : 7); break;
      case 6: if( idx < sizeof( rx.buf)) rx.buf[idx] = c;
              if( rx.cls == 0x0A && rx.id == 0x04) monVerByte( idx, c);
              idx++; ca += c; cb += ca;
              if( idx >= rx.len) st = 7;
              break;
      case 7: st = c == ca ? 8 : 0; break;
      case 8: st = 0; return c == cb;
   }
   return false;
}

static void put16( uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
static void put32( uint8_t *p, uint32_t v)
{ p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }

// ------------------------- Timer1 / PPS timing ---------------------------
// Timer1 always counts TIMEPULSE edges on D5 (T1) in hardware.  While
// syncing (1 PPS) it is preloaded with 0xFFFF so each PPS edge overflows it;
// the overflow ISR timestamps the edge with micros().  That is good to about
// 1 ms (SoftwareSerial can delay the ISR), far inside the 100 ms needed.

volatile uint32_t ppsTick[8];   // micros() of the last PPS edges
volatile uint8_t  ppsCount;

ISR( TIMER1_OVF_vect)
{
   TCNT1 = 0xFFFF;
   ppsTick[ppsCount & 7] = micros();
   ppsCount++;
}

static void timerCountPps( void)
{
   cli();
   TIMSK1 = 0;
   TCCR1B = 0;
   TCCR1A = 0;                     // no compare outputs on pins
   TCNT1 = 0xFFFF;
   ppsCount = 0;
   TIFR1 = _BV( ICF1) | _BV( OCF1B) | _BV( OCF1A) | _BV( TOV1);
   TCCR1B = _BV( CS12) | _BV( CS11) | _BV( CS10);   // normal, T1 rising
   TIMSK1 = _BV( TOIE1);
   sei();
}

// ------------------------------ GPS state ---------------------------------

volatile bool gpsOk;            // GPS has a fix: valid RMC seen recently
uint32_t lastUtcMillis;
uint32_t lastUtcSec;            // UTC second of day of the last valid RMC
uint32_t lastUtcTick;           // its arrival time, micros()
bool     newUtc;
bool     ackSeen, ackOk;
uint8_t  ackCls, ackId;

static void onMessage( void)
{
   if( rx.cls == 0x05 && rx.len == 2)                       // ACK-ACK / NAK
   {
      ackSeen = true;
      ackOk = rx.id == 0x01;
      ackCls = rx.buf[0];
      ackId = rx.buf[1];
   }
   else if( rx.cls == 0x0A && rx.id == 0x04 && rx.len >= 40) gpsInfo = true;   // MON-VER
}

static char    nmea[90];        // NMEA sentence being received
static uint8_t nmeaLen;
static bool    inNmea;

static int hexval( char c);
static uint8_t dig2( const char *p) { return (p[0] - '0') * 10 + (p[1] - '0'); }

// GPS status from the last GGA sentence (for the $ST line).
static uint8_t  ggaQual, ggaSats;
static char     ggaHdop[6], ggaLat[13], ggaLon[14], ggaAlt[9];
static uint32_t ggaMillis;

// Copy NMEA field i (0 = after the sentence name) of nmea[] into dst.
static void nmeaField( uint8_t i, char *dst, uint8_t len)
{
   const char *p = nmea;
   for( uint8_t f = 0; f <= i; f++)
   {
      p = strchr( p, ',');
      if( !p) { dst[0] = 0; return; }
      p++;
   }
   uint8_t n = 0;
   while( *p && *p != ',' && *p != '*' && n < len - 1) dst[n++] = *p++;
   dst[n] = 0;
}

// $xxGGA,time,lat,N,lon,E,quality,sats,hdop,alt,M,...
static void onGga( void)
{
   char b[14], h[2];
   nmeaField( 5, b, 3);  ggaQual = atoi( b);
   nmeaField( 6, b, 4);  ggaSats = atoi( b);
   nmeaField( 7, ggaHdop, sizeof( ggaHdop));
   nmeaField( 8, ggaAlt, sizeof( ggaAlt));
   nmeaField( 1, b, 12); nmeaField( 2, h, 2);
   snprintf_P( ggaLat, sizeof( ggaLat), PSTR( "%s%s"), b, h);
   nmeaField( 3, b, 13); nmeaField( 4, h, 2);
   snprintf_P( ggaLon, sizeof( ggaLon), PSTR( "%s%s"), b, h);
   ggaMillis = millis();
}

// Append " q=.. sats=.. hdop=.. lat=.. lon=.. alt=.." to out.
static void appendGps( void)
{
   bool fresh = ggaMillis && millis() - ggaMillis < 3000;
   size_t k = strlen( out);
   snprintf_P( out + k, sizeof( out) - k, PSTR( " q=%u sats=%u hdop=%s lat=%s lon=%s alt=%s"),
               fresh ? ggaQual : 0, fresh ? ggaSats : 0,
               fresh && ggaHdop[0] ? ggaHdop : "-",
               fresh && ggaQual && ggaLat[1] ? ggaLat : "-",
               fresh && ggaQual && ggaLon[1] ? ggaLon : "-",
               fresh && ggaQual && ggaAlt[0] ? ggaAlt : "-");
}

// A complete NMEA sentence (without CR LF) is in nmea[].
static void onNmea( uint32_t tick)
{
   // Checksum
   char *star = strrchr( nmea, '*');
   if( !star || hexval( star[1]) < 0 || hexval( star[2]) < 0) return;
   uint8_t cs = 0;
   for( char *q = nmea + 1; q < star; q++) cs ^= (uint8_t) *q;
   if( cs != (hexval( star[1]) << 4 | hexval( star[2]))) return;

   if( !strncmp_P( nmea + 3, PSTR( "GGA,"), 4)) { onGga(); return; }

   // $xxRMC,hhmmss.ss,A,...   (any talker: GP, GN, GL, GA, BD)
   if( strncmp_P( nmea + 3, PSTR( "RMC,"), 4)) return;
   const char *t = nmea + 7;
   const char *st = strchr( t, ',');
   if( !st || st - t < 6 || st[1] != 'A') return;            // no fix
   for( uint8_t i = 0; i < 6; i++) if( !isdigit( t[i])) return;
   int32_t s = dig2( t) * 3600L + dig2( t + 2) * 60L + dig2( t + 4);
   if( t[6] == '.' && isdigit( t[7]) && t[7] >= '5') s++;    // round
   if( s >= 86400L) s -= 86400L;
   lastUtcSec = s;
   lastUtcTick = tick;
   lastUtcMillis = millis();
   newUtc = true;
}

// Read everything the GPS has sent and parse it.
static void gpsService( void)
{
   while( gps.available())
   {
      uint8_t c = gps.read();
      if( c == '$') { inNmea = true; nmeaLen = 0; }
      if( inNmea)
      {
         if( c == '\n')
         {
            nmea[nmeaLen] = 0;
            inNmea = false;
            onNmea( micros());
         }
         else if( c != '\r')
         {
            if( nmeaLen < sizeof( nmea) - 1) nmea[nmeaLen++] = c;
            else inNmea = false;                          // not NMEA
         }
      }
      if( ubxFeed( c)) onMessage();
   }
   gpsOk = lastUtcMillis && millis() - lastUtcMillis < 2500;
}

// ------------------------------ Transmitter -------------------------------

volatile uint32_t utcSec;        // UTC second of day now running
volatile uint32_t secondCount;   // carrier seconds since sync
volatile bool     armed;
volatile bool     abortTx;
volatile bool     txActive;      // state for the second about to start
volatile uint16_t symIdx;
volatile uint16_t secInSym;
bool needSync;
uint32_t lockMillis;             // millis() when the carrier lock was made

// Called from the ISR.  Saves and restores EEAR/EEDR so that an EEPROM
// write the main code is part-way through setting up is not disturbed.
static inline uint8_t bitAt( uint16_t i)
{
   uint16_t saveAddr = EEAR;
   uint8_t  saveData = EEDR;
   while( EECR & _BV( EEPE)) ;                    // finish any write
   EEAR = EE_BITS + (i >> 3);
   EECR |= _BV( EERE);
   uint8_t b = EEDR;
   EEAR = saveAddr;
   EEDR = saveData;
   b = (b >> (7 - (i & 7))) & 1;
   return invertData ? !b : b;
}

// Runs once per GPS second, at compare B: at least 2.5 ms before the
// UTC second.  Works out the bit and enable state for the second about to
// start and, if either changes, waits for the carrier edge at the second
// (Timer1 returns to 0 on it) and writes D3 and D2 together.
ISR( TIMER1_COMPB_vect)
{
   uint32_t n = utcSec + 1 >= 86400UL ? 0 : utcSec + 1;  // second about to start

   if( abortTx) { txActive = false; abortTx = false; }
   if( txActive && ++secInSym >= symbolSec)
   {
      secInSym = 0;
      if( ++symIdx >= nBits) txActive = false;
   }
   if( !txActive && armed && gpsOk && txEnable && msgValid &&
       n % startPeriodS == 0)
   {
      txActive = true;
      symIdx = 0;
      secInSym = 0;
   }

   uint8_t want = IDLE_OUT;
   if( txActive) want = (bitAt( symIdx) ? MOD_BIT : 0) | EN_BIT;

   if( (PORTD & (MOD_BIT | EN_BIT)) != want)
   {
      uint16_t from = OCR1B;
      uint32_t guard = 8000000UL;            // ~4 s: carrier has stopped
      while( TCNT1 >= from && --guard) ;     // until the edge at the second
      PORTD = (PORTD & ~(MOD_BIT | EN_BIT)) | want;
   }

   utcSec = n;
   secondCount++;
}

// ---------------------------- Commands from PC ----------------------------

static uint16_t crc16( uint16_t crc, uint8_t b)
{
   crc ^= (uint16_t) b << 8;
   for( uint8_t i = 0; i < 8; i++)
      crc = crc & 0x8000 ? (crc << 1) ^ 0x1021 : crc << 1;
   return crc;
}

static int hexval( char c)
{
   if( c >= '0' && c <= '9') return c - '0';
   c = toupper( c);
   if( c >= 'A' && c <= 'F') return c - 'A' + 10;
   return -1;
}

// Parse a hex string into p; returns byte count or -1.
static int parseHex( const char *s, uint8_t *p, int max)
{
   int n = 0;
   while( *s)
   {
      if( *s == ' ') { s++; continue; }
      int h = hexval( s[0]), l = s[1] ? hexval( s[1]) : -1;
      if( h < 0 || l < 0 || n >= max) return -1;
      p[n++] = h << 4 | l;
      s += 2;
   }
   return n;
}

static uint16_t curSeq;

static void replyP( bool ok, const char *fmt, ...)    // fmt in PROGMEM
{
   int k = snprintf_P( out, sizeof( out), ok ? PSTR( "%u OK ") : PSTR( "%u ERR "),
                       curSeq);
   if( fmt)
   {
      va_list ap;
      va_start( ap, fmt);
      vsnprintf_P( out + k, sizeof( out) - k, fmt, ap);
      va_end( ap);
   }
   else out[k - 1] = 0;
   emit();
}
#define OK( f, ...)  replyP( true, PSTR( f), ##__VA_ARGS__)
#define OK0()        replyP( true, NULL)
#define ERR( f, ...) replyP( false, PSTR( f), ##__VA_ARGS__)

static void cmdGet( void)
{
   char hx[5];
   snprintf_P( hx, sizeof( hx), PSTR( "%04X"), bitsCrc);
   OK( "ver=" FW_VERSION " carrier=%lu symbol=%u every=%u invert=%u enable=%u "
       "code=%s crc=%u nbits=%u bcrc=%s valid=%u cap=%u gpsmod=%s gpsfw=%s gpssw=%s gpshw=%s",
       (unsigned long) carrierHz, symbolSec, everyMin, invertData ? 1 : 0,
       txEnable ? 1 : 0, codeName, crcLen, nBits, hx, msgValid ? 1 : 0,
       BITS_CAP, gpsMod[0] ? gpsMod : "-", gpsFw[0] ? gpsFw : "-",
       gpsSw[0] ? gpsSw : "-", gpsHw[0] ? gpsHw : "-");
}

static void cmdSet( char *args)
{
   // Validate everything first, then apply.
   uint32_t c = carrierHz; uint16_t sy = symbolSec, ev = everyMin;
   int inv = invertData, en = txEnable, cl = crcLen;
   char cn[12]; strcpy( cn, codeName);
   bool txAffecting = false;

   for( char *tok = strtok( args, " "); tok; tok = strtok( NULL, " "))
   {
      char *eq = strchr( tok, '=');
      if( !eq) { ERR( "bad %s", tok); return; }
      *eq = 0;
      const char *v = eq + 1;
      long x = atol( v);
      if( !strcasecmp_P( tok, PSTR( "carrier")))
      {
         if( x < 2 || x > 65536L) { ERR( "carrier 2..65536"); return; }
         if( (uint32_t) x != c) txAffecting = true;
         c = x;
      }
      else if( !strcasecmp_P( tok, PSTR( "symbol")))
      {
         if( x < 1 || x > 3600) { ERR( "symbol 1..3600"); return; }
         if( x != sy) txAffecting = true;
         sy = x;
      }
      else if( !strcasecmp_P( tok, PSTR( "every")))
      {
         if( x < 1 || x > 1440 || 1440 % x) { ERR( "every must divide 1440"); return; }
         if( x != ev) txAffecting = true;
         ev = x;
      }
      else if( !strcasecmp_P( tok, PSTR( "invert")))
      {
         if( (x ? 1 : 0) != inv) txAffecting = true;
         inv = x ? 1 : 0;
      }
      else if( !strcasecmp_P( tok, PSTR( "enable"))) en = x ? 1 : 0;
      else if( !strcasecmp_P( tok, PSTR( "crc")))
      {
         if( x < 0 || x > 32) { ERR( "crc 0..32"); return; }
         cl = x;
      }
      else if( !strcasecmp_P( tok, PSTR( "code")))
      {
         if( strlen( v) > 11) { ERR( "code too long"); return; }
         strcpy( cn, v);
      }
      else { ERR( "unknown %s", tok); return; }
   }
   if( txAffecting && txActive) { ERR( "busy transmitting"); return; }

   bool carrierChanged = c != carrierHz;
   cli();
   carrierHz = c; symbolSec = sy; everyMin = ev;
   startPeriodS = (uint32_t) ev * 60;
   invertData = inv; txEnable = en;
   sei();
   crcLen = cl;
   strcpy( codeName, cn);

   eeprom_update_dword( (uint32_t *) EE_CARRIER, c);
   eeprom_update_word( (uint16_t *) EE_SYMBOL, sy);
   eeprom_update_word( (uint16_t *) EE_EVERY, ev);
   eeprom_update_byte( (uint8_t *) EE_INVERT, inv);
   eeprom_update_byte( (uint8_t *) EE_ENABLE, en);
   eeprom_update_byte( (uint8_t *) EE_CRCLEN, cl);
   eeprom_update_block( cn, (void *) EE_CODE, 12);

   if( carrierChanged) needSync = true;
   OK0();
}

static void handleLine( char *p)
{
   if( *p == '$') p++;
   // Passthrough exit while not (yet) in passthrough: e.g. the PC opened the port,
   // the board reset, and the line arrived during start-up.  Cancel the pending
   // passthrough so the Arduino starts normally.  No reply (the line isn't a command).
   if( !strncmp_P( p, PSTR( "PEBN,EXIT"), 9) || !strcasecmp_P( p, PSTR( "EXIT")))
   {
      if( passReq)
      {
         passReq = false;
         eeprom_update_byte( (uint8_t *) EE_PASS, 0);
         LOG( "GPS passthrough cancelled");
      }
      return;
   }
   if( !strncmp_P( p, PSTR( "PEBN,"), 5)) return;

   // Optional checksum: the last '*' followed by exactly two hex digits.
   char *star = strrchr( p, '*');
   if( star && hexval( star[1]) >= 0 && hexval( star[2]) >= 0 && !star[3])
   {
      uint8_t cs = 0;
      for( char *q = p; q < star; q++) cs ^= (uint8_t) *q;
      if( cs != (hexval( star[1]) << 4 | hexval( star[2]))) return;  // corrupt
      *star = 0;
   }

   curSeq = 0;
   if( isdigit( *p)) curSeq = strtoul( p, &p, 10);
   while( *p == ' ') p++;
   if( !*p) return;

   char *cmd = p;
   while( *p && *p != ' ') p++;
   if( *p) { *p++ = 0; while( *p == ' ') p++; }
   char *args = p;

   if( !strcasecmp_P( cmd, PSTR( "VER"))) OK( "EbNautTx " FW_VERSION);
   else if( !strcasecmp_P( cmd, PSTR( "GET"))) cmdGet();
   else if( !strcasecmp_P( cmd, PSTR( "SET"))) cmdSet( args);
   else if( !strcasecmp_P( cmd, PSTR( "MSG?")))
   {
      char m[128];
      eeprom_read_block( m, (void *) EE_MSG, 128);
      m[127] = 0;
      OK( "%s", m);
   }
   else if( !strcasecmp_P( cmd, PSTR( "MSG")))
   {
      size_t n = strlen( args);
      if( n > 127) { ERR( "text too long"); return; }
      eeprom_update_block( args, (void *) EE_MSG, n + 1);
      OK0();
   }
   else if( !strcasecmp_P( cmd, PSTR( "BB")))
   {
      long n = atol( args);
      if( txActive) { ERR( "busy transmitting"); return; }
      if( n < 1 || n > (long) BITS_CAP) { ERR( "nbits 1..%u", BITS_CAP); return; }
      msgValid = false;
      eeprom_update_byte( (uint8_t *) EE_VALID, 0);
      pendingBits = n;
      OK0();
   }
   else if( !strcasecmp_P( cmd, PSTR( "BW")))
   {
      if( !pendingBits) { ERR( "no BB"); return; }
      long off = strtol( args, &p, 10);
      uint8_t b[32];
      int n = parseHex( p, b, sizeof( b));
      uint16_t nbytes = (pendingBits + 7) / 8;
      if( n <= 0 || off < 0 || off + n > nbytes) { ERR( "bad BW"); return; }
      eeprom_update_block( b, (void *)(EE_BITS + off), n);
      OK0();
   }
   else if( !strcasecmp_P( cmd, PSTR( "BE")))
   {
      if( !pendingBits) { ERR( "no BB"); return; }
      uint16_t want = strtoul( args, NULL, 16);
      uint16_t crc = 0xffff, nbytes = (pendingBits + 7) / 8;
      for( uint16_t i = 0; i < nbytes; i++)
         crc = crc16( crc, eeprom_read_byte( (const uint8_t *)(EE_BITS + i)));
      if( crc != want) { ERR( "crc mismatch %04X", crc); return; }
      cli(); nBits = pendingBits; msgValid = true; sei();
      bitsCrc = crc;
      pendingBits = 0;
      eeprom_update_word( (uint16_t *) EE_NBITS, nBits);
      eeprom_update_word( (uint16_t *) EE_BCRC, crc);
      eeprom_update_byte( (uint8_t *) EE_VALID, 1);
      OK0();
   }
   else if( !strcasecmp_P( cmd, PSTR( "STOP"))) { abortTx = true; OK0(); }
   else if( !strcasecmp_P( cmd, PSTR( "SYNC")))
   {
      if( txActive) { ERR( "busy transmitting"); return; }
      needSync = true;
      OK0();
   }
   else if( !strcasecmp_P( cmd, PSTR( "PASS")))
   {
      eeprom_update_byte( (uint8_t *) EE_PASS, 1);
      passReq = true;                  // any transmission is abandoned
      OK0();
   }
   else ERR( "unknown command %s", cmd);
}

static char line[176];
static uint8_t lineLen;

static void usbService( void)
{
   while( Serial.available())
   {
      char c = Serial.read();
      if( c == '\r') continue;
      if( c == '\n')
      {
         line[lineLen] = 0;
         lineLen = 0;
         handleLine( line);
      }
      else if( lineLen < sizeof( line) - 1) line[lineLen++] = c;
   }
}

// Everything that must keep running while we wait for something.
static void service( void)
{
   gpsService();
   usbService();
   digitalWrite( PIN_LED_GPS, gpsOk);
   digitalWrite( PIN_LED_CARR, armed && gpsOk && !(PORTD & EN_BIT));   // one or the other
   digitalWrite( PIN_LED_MOD, (PORTD & EN_BIT) != 0);
}

// ---------------------------- GPS configuration ---------------------------

static bool sendCfg( uint8_t id, const uint8_t *p, uint16_t len)
{
   for( uint8_t attempt = 0; attempt < 3; attempt++)
   {
      ackSeen = false;
      ubxSend( 0x06, id, p, len);
      uint32_t t = millis();
      while( millis() - t < 1200)
      {
         service();
         if( ackSeen && ackCls == 0x06 && ackId == id)
         {
            if( ackOk) return true;
            break;                    // NAK: try again
         }
      }
   }
   return false;
}

// ---- u-blox 9 / M10 (e.g. G10A-F30): settings are key/value pairs sent with
// UBX-CFG-VALSET; the older CFG-PRT / RATE / MSG / TP5 messages don't apply.
// RAM layer only: nothing is stored in the GPS.

static bool isGen9( void)        // from MON-VER: M10 = 000A0000, 9 = 00190000
{
   return !strcmp_P( gpsHw, PSTR( "000A0000")) || !strcmp_P( gpsHw, PSTR( "00190000"));
}

static uint8_t vs[96], vsLen;    // VALSET payload being built

static void vsBegin( void)
{
   memset( vs, 0, 4);
   vs[1] = 1;                    // layers: RAM
   vsLen = 4;
}

// Add a key.  The value's size is coded in the key.  8-byte keys here are
// doubles: val is the upper half (the lower half is 0).
static void vsAdd( uint32_t key, uint32_t val)
{
   put32( vs + vsLen, key);
   vsLen += 4;
   switch( (uint8_t)(key >> 28))
   {
      case 5:  put32( vs + vsLen, 0); put32( vs + vsLen + 4, val); vsLen += 8; break;
      case 4:  put32( vs + vsLen, val); vsLen += 4; break;
      case 3:  put16( vs + vsLen, val); vsLen += 2; break;
      default: vs[vsLen++] = val;
   }
}

static bool vsSend( void) { return sendCfg( 0x8A, vs, vsLen); }

// NMEA sentences on UART1.  all = true adds GSA (fix mode) but not GSV: with
// four satellite systems GSV alone can fill 9600 baud.
static void vsNmea( bool all)
{
   vsAdd( 0x209100ACUL, 1);              // RMC
   vsAdd( 0x209100BBUL, 1);              // GGA
   vsAdd( 0x209100C0UL, all ? 1 : 0);    // GSA
   vsAdd( 0x209100CAUL, 0);              // GLL
   vsAdd( 0x209100C5UL, 0);              // GSV
   vsAdd( 0x209100B1UL, 0);              // VTG
}

static bool vsTimepulse( bool carrier)
{
   vsBegin();
   vsAdd( 0x20050023UL, carrier ? 1 : 0);        // PULSE_DEF: frequency / period
   vsAdd( 0x20050030UL, carrier ? 0 : 1);        // PULSE_LENGTH_DEF: ratio / length
   if( carrier)
   {
      vsAdd( 0x40050024UL, carrierHz);           // FREQ_TP1
      vsAdd( 0x40050025UL, carrierHz);           // FREQ_LOCK_TP1
      vsAdd( 0x5005002AUL, 0);                   // DUTY_TP1: 0 %, off until locked
      vsAdd( 0x5005002BUL, 0x40490000UL);        // DUTY_LOCK_TP1: 50.0 %
   }
   else
   {
      vsAdd( 0x40050002UL, 1000000UL);           // PERIOD_TP1, us
      vsAdd( 0x40050003UL, 1000000UL);           // PERIOD_LOCK_TP1
      vsAdd( 0x40050004UL, 0);                   // LEN_TP1: 0, off until locked
      vsAdd( 0x40050005UL, 100000UL);            // LEN_LOCK_TP1, us
   }
   vsAdd( 0x10050008UL, 1);                      // SYNC_GNSS_TP1
   vsAdd( 0x10050009UL, 1);                      // USE_LOCKED_TP1
   vsAdd( 0x1005000AUL, 1);                      // ALIGN_TO_TOW_TP1
   vsAdd( 0x1005000BUL, 1);                      // POL_TP1: rising edge at the second
   vsAdd( 0x2005000CUL, 0);                      // TIMEGRID_TP1: UTC
   vsAdd( 0x10050007UL, 1);                      // TP1_ENA
   return vsSend();
}

// ---- Which GPS is it, and at what speed?

static void gpsBegin( uint32_t baud)
{
   gps.end();
   gps.begin( baud);
   inNmea = false;
}

static bool pollVersion( void)                   // UBX MON-VER
{
   gpsInfo = false;
   ubxSend( 0x0A, 0x04, NULL, 0);
   uint32_t t = millis();
   while( !gpsInfo && millis() - t < 1500) service();
   return gpsInfo;
}

// CFG-PRT, UART1: 8N1, GPS_BAUD, UBX+NMEA in and out (u-blox 6/7/8).  The
// port restarts, so no ACK wait.
static void sendCfgPrt( void)
{
   uint8_t p[20];
   memset( p, 0, 20);
   p[0] = 1;
   put32( p + 4, 0x000008D0);
   put32( p + 8, GPS_BAUD);
   put16( p + 12, 0x0003);
   put16( p + 14, 0x0003);
   ubxSend( 0x06, 0x00, p, 20);
}

// Find the GPS at GPS_BAUD, or tell one at GPS_BAUD_ALT to change to it.
// SoftwareSerial sends reliably at 38400 but can't keep up receiving, so that
// change is sent blind and then checked at GPS_BAUD.
static bool findGps( void)
{
   for( uint8_t round = 0; round < 2; round++)
   {
      if( pollVersion() || pollVersion())
      {
         if( round) LOG( "GPS switched from %lu to %lu baud", GPS_BAUD_ALT, GPS_BAUD);
         return true;
      }
      if( round) break;
      gpsBegin( GPS_BAUD_ALT);
      vsBegin();                                 // u-blox 9 / M10
      vsAdd( 0x10730001UL, 1);                   // UART1INPROT-UBX
      vsAdd( 0x10740001UL, 1);                   // UART1OUTPROT-UBX (ACKs)
      vsAdd( 0x10740002UL, 1);                   // UART1OUTPROT-NMEA
      vsNmea( false);                            // keep the link clear at 9600
      vsAdd( 0x40520001UL, GPS_BAUD);            // UART1-BAUDRATE
      ubxSend( 0x06, 0x8A, vs, vsLen);
      sendCfgPrt();                              // or an older one set to 38400
      delay( 100);
      gpsBegin( GPS_BAUD);
   }
   return false;
}

// NMEA output on UART1 (CFG-MSG, rate per navigation solution).  RMC and
// GGA always; GLL, GSA, GSV and VTG only when all = true (passthrough, so
// receive software sees a normal GPS).
static void setNmea( bool all)
{
   static const uint8_t ids[] PROGMEM = { 0x04, 0x00, 0x01, 0x02, 0x03, 0x05 };  // RMC GGA GLL GSA GSV VTG
   uint8_t p[3], failed = 0;
   if( isGen9())
   {
      vsBegin();
      vsNmea( all);
      if( !vsSend()) LOG( "NMEA output: GPS did not confirm the setting");
      else if( all) LOG( "NMEA output set to RMC + GGA + GSA, confirmed");
      else LOG( "NMEA output set to RMC + GGA only, confirmed");
      return;
   }
   for( uint8_t i = 0; i < sizeof( ids); i++)
   {
      p[0] = 0xF0; p[1] = pgm_read_byte( ids + i); p[2] = i < 2 || all ? 1 : 0;
      if( !sendCfg( 0x01, p, 3)) failed++;
   }
   if( failed) LOG( "NMEA output: GPS did not confirm %u of 6 settings%s", failed,
                    all ? "" : " (it may still send GSV etc.)");
   else if( all) LOG( "NMEA output set to all sentences (RMC GGA GLL GSA GSV VTG), confirmed");
   else LOG( "NMEA output set to RMC + GGA only, confirmed");
}

static void configureGps( void)
{
   static bool told;                  // module logged once
   uint8_t p[6];

   if( !findGps()) LOG( "GPS module: no reply to MON-VER (not a u-blox, or not wired to D8/D9?)");
   else if( !told)
   {
      told = true;
      LOG( "GPS module: mod=%s fw=%s sw=%s hw=%s", gpsMod[0] ? gpsMod : "-",
           gpsFw[0] ? gpsFw : "-", gpsSw[0] ? gpsSw : "-", gpsHw[0] ? gpsHw : "-");
   }

   if( isGen9())
   {
      vsBegin();
      vsAdd( 0x30210001UL, 1000);     // RATE-MEAS, ms
      vsAdd( 0x30210002UL, 1);        // RATE-NAV
      if( !vsSend()) LOG( "no ACK for CFG-VALSET (rate)");
      setNmea( false);
      return;
   }

   sendCfgPrt();                      // UBX out is needed for the ACKs
   uint32_t t = millis();
   while( millis() - t < 200) service();

   // CFG-RATE: 1 s measurement, 1 nav solution per measurement, GPS time
   put16( p, 1000); put16( p + 2, 1); put16( p + 4, 1);
   if( !sendCfg( 0x08, p, 6)) LOG( "no ACK for CFG-RATE");

   // NMEA: only RMC (UTC + fix) and GGA (status for the PC).  At 9600 baud
   // the full set (GSV for 12+ satellites, several GSA ...) can fill the link,
   // and the GPS then drops sentences, RMC included.  NAV-TIMEUTC off
   // (version 2 turned it on; this keeps the GPS output plain NMEA).
   setNmea( false);
   p[0] = 0x01; p[1] = 0x21; p[2] = 0;
   if( !sendCfg( 0x01, p, 3)) LOG( "no ACK for CFG-MSG NAV-TIMEUTC");

}

// CFG-TP5, TIMEPULSE (tpIdx 0).
//   carrier = false: 1 PPS, 100 ms pulse, rising edge at the UTC second.
//   carrier = true : carrierHz square wave, rising edges aligned to the UTC
//                    second (alignToTow).
// Both give NO output (pin held low) until the GPS is locked: the unlocked
// pulse length / duty is 0 (lockedOtherSet selects the locked values).
static bool setTimepulse( bool carrier)
{
   if( isGen9()) return vsTimepulse( carrier);
   uint8_t p[32];
   memset( p, 0, 32);
   if( carrier)
   {
      put32( p + 8,  carrierHz);       // freqPeriod     (Hz, isFreq)
      put32( p + 12, carrierHz);       // freqPeriodLock
      put32( p + 16, 0);               // pulseLenRatio      0: off unlocked
      put32( p + 20, 0x80000000UL);    // pulseLenRatioLock  50 % (2^-32)
      // active, lockGpsFreq, lockedOtherSet, isFreq, alignToTow,
      // polarity (rising at top of second), gridUtcGps (UTC)
      put32( p + 28, 0x000000EF);
   }
   else
   {
      put32( p + 8,  1000000UL);       // period, us
      put32( p + 12, 1000000UL);
      put32( p + 16, 0);               // pulse length unlocked: off
      put32( p + 20, 100000UL);        // pulse length locked, us (isLength)
      // active, lockGpsFreq, lockedOtherSet, isLength, alignToTow,
      // polarity, gridUtcGps
      put32( p + 28, 0x000000F7);
   }
   return sendCfg( 0x31, p, 32);
}

// --------------------------- Lock to GPS carrier --------------------------

static void syncStatus( const char *stepP)
{
   static uint32_t last;
   if( millis() - last < 1000) return;
   last = millis();
   strcpy_P( out, PSTR( "ST state=sync step="));
   strcat_P( out, stepP);
   strcat_P( out, gpsOk ? PSTR( " gps=1") : PSTR( " gps=0"));
   appendGps();
   emit();
}

static bool syncToGps( void)
{
   armed = false;
   txActive = false;
   needSync = false;
   SET_IDLE();                      // LED off while syncing
   timerCountPps();

   LOG( "setting TIMEPULSE to 1 PPS");
   if( !setTimepulse( false)) { LOG( "no ACK for CFG-TP5"); return false; }

   LOG( "waiting for GPS fix and PPS on D5");
   uint32_t refUs = 0, refUtc = 0, usps = 0;
   const uint32_t NOMINAL = 1000000UL;          // micros() per second
   bool labelled = false;
   uint8_t waited = 0, lastCnt = 0;
   newUtc = false;
   uint32_t t0 = millis();
   while( millis() - t0 < 300000UL)
   {
      service();
      if( passReq) return false;
      syncStatus( PSTR( "pps"));
      if( !newUtc) continue;
      newUtc = false;

      uint8_t cnt;
      uint32_t ring[8];
      cli();
      cnt = ppsCount;
      for( uint8_t i = 0; i < 8; i++) ring[i] = ppsTick[i];
      sei();

      // The RMC for a second arrives after that second's PPS edge.
      uint32_t last = ring[(cnt - 1) & 7];
      int32_t age = (int32_t)(lastUtcTick - last);

      // Still here after 10 fixes: say what D5 is seeing
      if( ++waited % 10 == 0)
      {
         uint8_t n = cnt - lastCnt;
         lastCnt = cnt;
         if( !n) LOG( "GPS has a fix but no pulses on D5 in 10 s (pin is %s): check TIMEPULSE wire",
                      digitalRead( 5) ? "high" : "low");
         else LOG( "D5: %u pulses in 10 s, last interval %lu ms, RMC %ld ms after pulse", n,
                   (unsigned long)((last - ring[(cnt - 2) & 7]) / 1000), (long)(age / 1000));
      }
      if( cnt < 6) continue;
      if( age <= 0 || age > (int32_t)(NOMINAL * 9 / 10)) continue;

      bool good = true;
      for( uint8_t k = 1; k <= 4; k++)
      {
         uint32_t d = ring[(cnt - k) & 7] - ring[(cnt - k - 1) & 7];
         if( d < NOMINAL - NOMINAL / 50 || d > NOMINAL + NOMINAL / 50) good = false;
      }
      if( !good) continue;

      usps = (last - ring[(cnt - 5) & 7] + 2) / 4;   // Arduino us per GPS second
      refUs = last;
      refUtc = lastUtcSec;
      labelled = true;
      break;
   }
   if( !labelled) { LOG( "no valid PPS + RMC"); return false; }
   LOG( "PPS timed, Arduino us per GPS second %lu", (unsigned long) usps);

   TIMSK1 = 0;
   LOG( "setting TIMEPULSE to %lu Hz", (unsigned long) carrierHz);
   if( !setTimepulse( true)) { LOG( "no ACK for CFG-TP5"); return false; }

   // Timer1 now counts the carrier: CTC with TOP = one second of edges.
   const uint32_t rate = carrierHz;               // one tick per carrier edge
   uint32_t lead = (rate * 25 + 9999) / 10000;    // 2.5 ms, rounded up
   if( lead < 1) lead = 1;
   if( lead > rate - 1) lead = rate - 1;
   cli();
   TCCR1B = 0;
   OCR1A = (uint16_t)(rate - 1);
   OCR1B = (uint16_t)(rate - lead);
   TCNT1 = 0;
   TIFR1 = _BV( ICF1) | _BV( OCF1B) | _BV( OCF1A) | _BV( TOV1);
   TCCR1B = _BV( WGM12) | _BV( CS12) | _BV( CS11) | _BV( CS10);
   sei();

   t0 = millis();
   while( millis() - t0 < 2500) { service(); syncStatus( PSTR( "carrier")); }

   // Check the carrier is really there: Timer1 must be counting.
   uint16_t c0 = TCNT1;
   delay( 5);
   if( TCNT1 == c0) { LOG( "no carrier on D5"); return false; }

   // Set Timer1's count from the PPS timing, so it wraps at each UTC second
   // (to within ~1 ms).  Avoid the moment just before a second, when the
   // compare B interrupt is due.
   for( uint8_t attempt = 0; attempt < 50; attempt++)
   {
      cli();
      uint32_t el = micros() - refUs;
      uint32_t k = el / usps;                     // whole seconds since refUtc
      uint32_t e = el - k * usps;                 // micros into this second
      uint32_t ticks = (uint32_t)(((uint64_t) e * rate + usps / 2) / usps);
      if( ticks >= rate) { ticks -= rate; k++; }
      if( ticks >= 1 && ticks + 2 < rate - lead)
      {
         TCNT1 = ticks;
         TIFR1 = _BV( OCF1B) | _BV( OCF1A) | _BV( TOV1);
         utcSec = (refUtc + k) % 86400UL;
         secondCount = 0;
         TIMSK1 = _BV( OCIE1B);
         armed = true;
         sei();
         lockMillis = millis();
         LOG( "locked to GPS carrier");
         return true;
      }
      sei();
      delay( 7);
   }
   LOG( "could not set the carrier phase");
   return false;
}

static void syncUntilLocked( void)
{
   configureGps();
   while( !passReq && !syncToGps())
   {
      if( passReq) break;
      LOG( "retrying in 5 s");
      uint32_t t = millis();
      while( millis() - t < 5000 && !passReq) { service(); syncStatus( PSTR( "retry")); }
      if( !passReq) configureGps();
   }
}

// GPS passthrough: no transmitting; the Arduino looks like a plain GPS on
// USB.  Returns when the PC sends $PEBN,EXIT (or EXIT).
static void passthrough( void)
{
   cli();
   TIMSK1 = 0;
   TCCR1B = 0;                       // Timer1 stopped
   armed = false;
   txActive = false;
   SET_IDLE();                       // LED blinks only on the PPS pulse
   sei();

   if( !setTimepulse( false)) LOG( "no ACK for CFG-TP5 (1 PPS)");
   setNmea( true);                   // full NMEA, like a stand-alone GPS
   digitalWrite( PIN_LED_CARR, LOW);
   digitalWrite( PIN_LED_MOD, LOW);
   LOG( "GPS passthrough on: send $PEBN,EXIT to leave");
   Serial.flush();

   char l[16];
   uint8_t n = 0;
   for( ;;)
   {
      while( gps.available()) Serial.write( gps.read());
      digitalWrite( PIN_LED_GPS, digitalRead( 5));   // blinks with the PPS (only with a fix)
      while( Serial.available())
      {
         uint8_t c = Serial.read();
         gps.write( c);
         if( c == '\n' || c == '\r')
         {
            l[n] = 0;
            n = 0;
            if( !strncmp_P( l, PSTR( "$PEBN,EXIT"), 10) || !strcasecmp_P( l, PSTR( "EXIT")))
               goto done;
         }
         else if( n < sizeof( l) - 1) l[n++] = c;
      }
   }
done:
   eeprom_update_byte( (uint8_t *) EE_PASS, 0);
   passReq = false;
   inNmea = false;
   LOG( "GPS passthrough off, re-locking");
   needSync = true;
}

// ---------------------------------- Main ----------------------------------

static void hms( char *b, uint32_t s)
{
   snprintf_P( b, 9, PSTR( "%02u:%02u:%02u"), (unsigned)(s / 3600),
               (unsigned)((s / 60) % 60), (unsigned)(s % 60));
}

void setup()
{
   pinMode( 3, OUTPUT);  digitalWrite( 3, HIGH);   // MOD idle: LED off
   pinMode( 2, OUTPUT);  digitalWrite( 2, LOW);    // transmit enable
   pinMode( 5, INPUT);                             // TIMEPULSE (T1)
   pinMode( PIN_LED_GPS, OUTPUT);
   pinMode( PIN_LED_CARR, OUTPUT);
   pinMode( PIN_LED_MOD, OUTPUT);

   Serial.begin( 9600);
   loadSettings();
   LOG( "EbNautTx " FW_VERSION " started, %u bits stored%s", nBits,
        msgValid ? "" : " (none valid)");

   gps.begin( GPS_BAUD);
   syncUntilLocked();
}

void loop()
{
   static uint32_t lastSecond, lastSecondMillis, lastWarn;
   static uint8_t mismatches;

   service();
   if( passReq) { passthrough(); return; }

   if( newUtc)
   {
      newUtc = false;
      // The RMC for second s arrives during second s.
      uint32_t u;
      cli(); u = utcSec; sei();
      if( u == lastUtcSec) mismatches = 0;
      else if( ++mismatches >= 5 && !txActive)
      {
         LOG( "GPS time and carrier count disagree, resyncing");
         mismatches = 0;
         needSync = true;
      }
   }

   if( needSync && !txActive) { syncUntilLocked(); return; }

   uint32_t sc, u;
   bool tx;
   uint16_t si;
   cli(); sc = secondCount; u = utcSec; tx = txActive; si = symIdx; sei();

   if( sc != lastSecond)
   {
      lastSecond = sc;
      lastSecondMillis = millis();

      char t[9], nx[9];
      hms( t, u);
      uint32_t next = (u / startPeriodS + 1) * startPeriodS;
      if( next >= 86400UL) next = 0;
      hms( nx, next);
      snprintf_P( out, sizeof( out),
         PSTR( "ST state=run utc=%s gps=%u tx=%u sym=%u nbits=%u enable=%u "
               "valid=%u next=%s"),
         t, gpsOk ? 1 : 0, tx ? 1 : 0, tx ? si + 1 : 0, nBits,
         txEnable ? 1 : 0, msgValid ? 1 : 0, nx);
      appendGps();
      emit();
   }
   else if( millis() - lastSecondMillis > 2500 && millis() - lockMillis > 2500 &&
            millis() - lastWarn > 5000)
   {
      // Carrier stopped: GPS fix lost (TIMEPULSE is off without a fix) or
      // a wiring fault.  Abandon any transmission and re-lock.
      lastWarn = millis();
      cli();
      txActive = false;
      SET_IDLE();
      sei();
      LOG( "carrier stopped (GPS fix lost?) - re-locking when it returns");
      needSync = true;
   }
}
