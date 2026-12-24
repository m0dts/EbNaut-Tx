# EbNaut optical beacon: project notes for Claude Code

GPS-locked EbNaut BPSK transmitter for an optical (LED) beacon, plus a Windows control app. The receiver is the user's own OpticalBeaconRx (a C# port of ebnaut.c v1.1, decoder and interleaver included). It is already working: M0DTS decoded at about 13 dB Eb/N0 on 2026-11-26.

## Layout
- `EbNautTx/EbNautTx.ino`: Arduino Nano/Uno (ATmega328P, 16 MHz) firmware, v3.5. Compile: `& "$env:LOCALAPPDATA\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" compile -b arduino:avr:nano EbNautTx`
- `EbNautBits/src/`: Windows app (Win32 C, no frameworks)
  - `ebcore.c/h`: EbNaut encoder, a line-for-line port of the encode path of ebnaut.c v1.1 (Paul Nicholson, BSD licence; keep the notice). Character table, CRC table, polylist, K-1 flush, interleave().
  - `proto.c/h`: serial protocol helpers (framing, checksum, bit packing, CRC-16/CCITT-FALSE, key=value parsing).
  - `gui.c`: app UI. Two tabs: "Encoder and Arduino" and "Link budget".
  - `cli.c`: `ebnaut-bits.exe`, command-line encoder (same output as `ebnaut -e -t`).
- `Hardware/IRBeacon_Mod.kicad_sch`: schematic rev 3 (Nano, GY-NEO6MV2, 74HC86, BC817 LED driver, D1 Schottky, R4/R5 GPS RX divider, status LEDs R6-R8 / LED1-3). KiCad 6; the user's master, with the PCB, is outside this repo.
- `USAGE.html`: user guide with SVG diagrams. Keep it in step with any behaviour change.

## Build
- Arduino: Arduino IDE or arduino-cli, board Nano (or Uno). Uses only the built-in SoftwareSerial.
- Windows app, MSVC (what this PC has: VS 2022 Community; no gcc/zig). From `EbNautBits/src`, in PowerShell:
  `$bat = "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"`
  `cmd /c "`"$bat`" >nul && rc /nologo /fo app.res app.rc && cl /nologo /O2 /W3 /D_CRT_SECURE_NO_WARNINGS /Fe..\EbNautBits.exe gui.c ebcore.c proto.c app.res user32.lib gdi32.lib comdlg32.lib advapi32.lib comctl32.lib /link /SUBSYSTEM:WINDOWS"`
  `cmd /c "`"$bat`" >nul && cl /nologo /O2 /D_CRT_SECURE_NO_WARNINGS /Fe..\ebnaut-bits.exe cli.c ebcore.c"`
  Then delete `*.obj` and `app.res`. Close a running EbNautBits.exe first or the link fails.
- Windows app (MinGW gcc, alternative):
  `gcc -std=gnu99 -O2 -o EbNautBits.exe gui.c ebcore.c proto.c app.rc -mwindows -lgdi32 -lcomdlg32 -ladvapi32 -lcomctl32`
  `gcc -std=gnu99 -O2 -o ebnaut-bits.exe cli.c ebcore.c`
  The app.rc manifest enables Common Controls 6. Without windres, drop app.rc.

## Hardware and pins (fixed by the user's board)
- GPS TX -> D8, GPS RX <- D9 (SoftwareSerial 9600)
- GPS TIMEPULSE -> D5 (T1, required: Timer1 counts it) and XOR input A
- D3 = MOD -> XOR input B (0 = carrier, 1 = inverted). Idle (not transmitting: start-up, sync, fix lost, passthrough, between messages) D3 is HIGH, so with TIMEPULSE low the XOR output is high and the LED is off (user's request: LED must not sit on unmodulated).
- D2 = transmit enable (high while sending)
- D4 / D6 / D7 = optional status LEDs via 1k to GND: GPS lock / carrier on / modulation on; D6 goes off while D7 is on (v3.5). D10 (OC1B) kept free for a possible XOR-less design.
- USB serial 9600. It was 115200 before v2.2: SoftwareSerial holds interrupts off for about 1 ms per GPS byte, and at 9600 the UART buffer covers that.

## Firmware design (EbNautTx)
1. UBX config: CFG-PRT (UBX+NMEA out, 9600), CFG-RATE 1 Hz, NAV-TIMEUTC off, and (v3.4) NMEA cut to RMC + GGA only (GLL/GSA/GSV/VTG off; setNmea). UTC and fix come from RMC, status from GGA. Why: a multi-GNSS NEO-M8N with 12+ sats sends enough GSA/GSV to fill 9600 baud, RMC got dropped and the app showed "GPS LOST" with a good fix (G8AGN, 2026-11-29). Passthrough turns the full set back on. MON-VER is polled once: model/firmware go to the log ("GPS module: mod= fw= sw= hw=") and GET (gpsmod/gpsfw/gpssw/gpshw, '_' for space); EbNaut Bits shows them in the GPS group title.
2. CFG-TP5 = 1 PPS, with ZERO output while unlocked (unlocked pulse length / duty 0, lockedOtherSet).
3. Timer1 counts PPS edges on D5 (preloaded 0xFFFF; overflow ISR timestamps with micros(), ~1 ms). An RMC labels the second. Measures us per GPS second.
4. CFG-TP5 = carrier (isFreq, 50% duty locked, 0 unlocked, alignToTow, rising edge at the UTC second).
5. Timer1 switches to external clock on T1, CTC with OCR1A = carrier - 1 (one compare per GPS second). TCNT1 phase is set once from the PPS timing.
6. TIMER1_COMPB fires >= 2.5 ms (or one carrier cycle) before each second, works out the bit/enable for the coming second, busy-waits for TCNT1 to wrap (the carrier edge at the second), then writes D3 and D2 together.
7. Carrier stops (no fix) for > 2.5 s -> abort TX, D3/D2 low, re-lock. RMC/count mismatch 5 times while idle -> re-lock.
0. (v3.5) findGps(): MON-VER at 9600; if no reply, blind baud change sent at 38400 (SoftwareSerial can't receive reliably there), then checked at 9600. isGen9() (hw 000A0000 = M10, 00190000 = u-blox 9) selects CFG-VALSET (RAM layer; vs* functions) instead of CFG-PRT/RATE/MSG/TP5. M10 passthrough sends RMC+GGA+GSA only (GSV would fill 9600). Tested on a G10A-F30 and a NEO-6M (2026-12-24).
8. GPS passthrough (v3.2, `PASS`, EEPROM byte 3): no TX, Timer1 off, D2 low, D3 idle high, TP5 = 1 PPS, then raw GPS<->USB bytes both ways with no $ST/$LOG, so OpticalBeaconRx sees a plain GPS (it must keep working with a stand-alone GPS, so don't change the receiver for this). Exit on the line `$PEBN,EXIT` or `EXIT`, then re-lock. v3.3: the same line in normal mode cancels a pending passthrough (boards that reset when the port opens get it during start-up, before passthrough() runs). EbNautBits sends it on every Connect and keeps resending it (with VER) until the Arduino answers; NMEA arriving means it's in passthrough. The PPS comes from TIMEPULSE (D2 doesn't gate the LED, so the LED blinks briefly on each PPS).
- Settings and packed bits are in EEPROM (bits from address 160, 6912 bits max). The ISR reads EEPROM directly and saves/restores EEAR/EEDR.
- Serial protocol: `$<seq> CMD args*HH` -> `$<seq> OK|ERR ...*HH`. Commands: VER, GET, SET (carrier symbol every invert enable code crc), MSG?/MSG, BB/BW/BE (bit load with CRC check), STOP, SYNC. Unsolicited: `$ST ...` once a second (includes q= sats= hdop= lat= lon= alt=), `$LOG ...`.

## Verified so far
- Encoder: 330 random cases match an independent Python reference. The 4K19A/12-char example gives 424 symbols (Paul's docs). Round trip through Viterbi with 11% flipped bits.
- Firmware: simavr tests (protocol, EEPROM, scheduling, STOP, fix loss, GGA). simavr limitations: it can't clock Timer1 from T1, it garbles back-to-back SoftwareSerial bytes, and it doesn't honour ACIC. Real hardware works (the D5 version is confirmed on air).

## Lessons from testing
- The GPS board's own PPS LED leaked an unmodulated 2010 Hz into the receiver and caused strong "*****" decodes. Keep it covered.
- 74HC86 at 5 V with a 3.3 V TIMEPULSE is marginal; a 74HCT86 is recommended. Unused XOR inputs float in the schematic.

## User preferences
- Terse, practical. Remove unused code. Timing tolerance < 100 ms is fine.
- The user's current settings: carrier 2010 Hz, 8K19A, CRC 16, 2 s symbols, every 30 min, message M0DTS.
