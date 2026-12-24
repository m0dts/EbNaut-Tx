EbNaut Bits 2.8  +  EbNautTx 3.5
============================

EbNautBits\EbNautBits.exe   Windows app: encodes the message (identical to
                            ebnaut -e -t from ebnaut.c v1.1), reads and sends
                            the Arduino's settings and message, and shows the
                            GPS status and the Arduino's log.
EbNautBits\ebnaut-bits.exe  Command-line encoder, for scripts.
EbNautTx\EbNautTx.ino       Arduino Uno / Nano sketch (u-blox NEO-6/7/M8).

Quick start
-----------
1. Upload EbNautTx.ino with the Arduino IDE (board: Uno or Nano).
2. Run EbNautBits.exe, pick the Arduino's COM port, click Connect.
   The app reads the Arduino's settings and stored message automatically.
3. Type the message, choose code / CRC / symbol period / carrier / start
   interval, then click "Send to Arduino". The bits are checked with a CRC
   after loading and stored in EEPROM, so they survive power cycles.
4. The GPS panel shows fix, satellites, HDOP, position, locator and altitude;
   the Arduino log box shows its lock steps and warnings.

Wiring (Uno / Nano)
-------------------
  GPS TX         -> D8      GPS RX <- D9 (divider for a 3.3 V GPS)
  GPS TIMEPULSE  -> D5      (Timer1 counts it: the PPS while locking, then
                             the carrier; must be D5)
                 -> XOR input A
  D3             -> XOR input B   MOD: 0 = carrier, 1 = inverted carrier;
                                  high when idle, so the LED is off with
                                  no carrier
  D2             -> transmit enable, high while a message is being sent
  D4, D6, D7     -> optional status LEDs, each through 1k to GND:
                    D4 GPS lock, D6 carrier on, D7 modulation on (D6 or D7, not both)
  TIMEPULSE is 3.3 V: use a 74HCT86 at 5 V, or a 3.3 V XOR (74LVC1G86).
  D3 and D2 change together on a carrier edge, within about 1 ms of the UTC
  second.
  Cover or remove the GPS board's own TIMEPULSE LED: it flashes at the
  carrier frequency, unmodulated, and will swamp a nearby receiver.

GPS behaviour
-------------
  Works with u-blox 6, 7 and M8 modules, and u-blox M10 (e.g. G10A-F30).
  The GPS is found at 9600 or 38400 baud and set to 9600 automatically.
  TIMEPULSE gives no output at all until the GPS has a fix (PPS and carrier).
  The Arduino turns the GPS's NMEA output down to RMC and GGA only (the full
  set from a multi-GNSS module such as the NEO-M8N can overflow 9600 baud),
  and shows the GPS model in the GPS panel. The Arduino reads UTC and fix status
  from RMC (NMEA is not passed on to the PC). If the fix is lost the
  carrier stops, any transmission is abandoned and the Arduino re-locks when
  the fix returns.
  USB serial is now 9600 baud (Serial Monitor too): SoftwareSerial blocks
  interrupts while NMEA arrives, and 9600 keeps PC commands from being lost.

Buttons
-------
  Read from Arduino   fill the app from the Arduino's settings and message,
                      and say whether its stored bits match the message
  Send to Arduino     store settings + message + bits (refused while it is
                      transmitting: Stop TX first, or wait)
  Stop TX             aborts the transmission and turns "Transmit enabled"
                      off, so it doesn't restart at the next start time
  Resync              re-locks to the GPS (carrier stops for a few seconds)
  GPS passthrough     no transmitting: the Arduino becomes a plain GPS on
                      its COM port (raw NMEA/UBX both ways, TIMEPULSE =
                      1 PPS) for OpticalBeaconRx. Kept after power-off;
                      click Connect here to go back to transmitting.
  Changing the carrier frequency also makes the Arduino re-lock.

Limits
------
  Up to 6912 bits are stored (e.g. 138 characters with 8K19A and CRC 16;
  the app tells you if a message is too long). Symbol period: whole seconds
  for the Arduino. Start interval: minutes that divide 1440 (5, 10, 15, 30...).
  Carrier 2..65536 Hz (a NEO-6 can only do up to 1000 Hz).

Notes
-----
  * The app opens the port with DTR off so connecting doesn't reset the
    Arduino. If your USB adapter still resets it, a 10 uF capacitor from
    RESET to GND (after uploading) stops that.
  * You can also type commands in the Arduino Serial Monitor (9600,
    newline), e.g. GET, SET enable=0, MSG?. See the top of the sketch.
  * Neither exe needs installing. They are unsigned, so SmartScreen may warn
    the first time: More info -> Run anyway.

Source: EbNautBits\src (ebcore.c keeps Paul Nicholson's BSD licence).
