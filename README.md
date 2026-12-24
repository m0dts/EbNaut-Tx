# EbNaut-Tx

GPS-locked EbNaut BPSK transmitter for an optical (LED) beacon: an Arduino Nano/Uno with a u-blox GPS, plus a Windows app to encode the message and control the Arduino.

- **EbNautTx 3.5** (`EbNautTx/EbNautTx.ino`): Arduino firmware. The GPS TIMEPULSE gives the carrier; the Arduino flips its phase through an XOR gate on carrier edges at each UTC second.
- **EbNaut Bits 2.8** (`EbNautBits/`): Windows app (encoder identical to `ebnaut -e -t` from ebnaut.c v1.1). It sends the settings and message to the Arduino and shows the GPS status and the Arduino's log. Also `ebnaut-bits.exe`, a command-line encoder.
- **Hardware** (`Hardware/`): KiCad schematic (Nano, GY-NEO6MV2, 74HC86, BC817 LED driver).

![EbNaut Bits](docs/screenshot.png)

**Download:** [Releases](https://github.com/m0dts/EbNaut-Tx/releases): the ready-to-run Windows apps, firmware, schematic and docs. Full guide: [USAGE.html](USAGE.html).

The matching receiver is [OpticalBeaconRx](https://github.com/m0dts/OpticalBeaconRx).

## Quick start

1. Upload `EbNautTx/EbNautTx.ino` with the Arduino IDE (board: Uno or Nano).
2. Run `EbNautBits.exe`, pick the Arduino's COM port, click Connect. The app reads the Arduino's settings and stored message automatically.
3. Type the message, choose code / CRC / symbol period / carrier / start interval, then click "Send to Arduino". The bits are checked with a CRC after loading and stored in EEPROM, so they survive power cycles. The start interval turns red, with a suggestion, if it is shorter than the transmission or doesn't divide 1440.
4. The GPS panel shows fix, satellites, HDOP, position, locator and altitude; the Arduino log box shows its lock steps and warnings.

## Wiring (Uno / Nano)

```
GPS TX         -> D8      GPS RX <- D9 (divider for a 3.3 V GPS)
GPS TIMEPULSE  -> D5      (Timer1 counts it: the PPS while locking, then
                           the carrier; must be D5)
               -> XOR input A
D3             -> XOR input B   MOD: 0 = carrier, 1 = inverted carrier;
                                high when idle, so the LED is off with no carrier
D2             -> transmit enable, high while a message is being sent
D4             -> optional LED: GPS lock       (each LED: pin -> 1k -> LED -> GND)
D6             -> optional LED: carrier on (off while a message is sent)
D7             -> optional LED: modulation on (message being sent)
```

TIMEPULSE is 3.3 V: use a 74HCT86 at 5 V, or a 3.3 V XOR (74LVC1G86). D3 and D2 change together on a carrier edge, within about 1 ms of the UTC second. Cover or remove the GPS board's own TIMEPULSE LED: it flashes at the carrier frequency, unmodulated, and will swamp a nearby receiver.

![Schematic](Hardware/IRBeacon_Mod.png)

## GPS behaviour

Supported: u-blox 6, 7 and M8 modules, and u-blox M10 such as the G10A-F30 (firmware 3.5). The Arduino looks for the GPS at 9600 baud, then at 38400 (the M10 default) and switches it to 9600. Nothing needs setting in u-center.

TIMEPULSE gives no output at all until the GPS has a fix (PPS and carrier). The GPS keeps its normal NMEA output; the Arduino reads UTC and fix status from RMC. If the fix is lost the carrier stops, any transmission is abandoned and the Arduino re-locks when the fix returns. USB serial is 9600 baud.

## Buttons

| Button | What it does |
|---|---|
| Read from Arduino | fill the app from the Arduino's settings and message, and say whether its stored bits match the message |
| Send to Arduino | store settings + message + bits (refused while it is transmitting: Stop TX first, or wait) |
| Stop TX | aborts the transmission and turns "Transmit enabled" off, so it doesn't restart at the next start time |
| Resync | re-locks to the GPS (carrier stops for a few seconds). Changing the carrier frequency also makes the Arduino re-lock. |
| GPS passthrough | no transmitting: the Arduino becomes a plain GPS on its COM port (raw NMEA/UBX both ways, TIMEPULSE = 1 PPS) for OpticalBeaconRx. Kept after power-off; click Connect here to go back to transmitting. |

## Limits

Up to 6912 bits are stored (e.g. 138 characters with 8K19A and CRC 16; the app tells you if a message is too long). Symbol period: whole seconds. Start interval: minutes that divide 1440 (5, 10, 15, 30...). Carrier 2..65536 Hz (a NEO-6 can only do up to 1000 Hz).

## Notes

- The app opens the port with DTR off so connecting doesn't reset the Arduino. If your USB adapter still resets it, a 10 µF capacitor from RESET to GND (after uploading) stops that.
- You can also type commands in the Arduino Serial Monitor (9600, newline), e.g. `GET`, `SET enable=0`, `MSG?`. See the top of the sketch.
- Neither exe needs installing. They are unsigned, so SmartScreen may warn the first time: More info -> Run anyway.

## Building the Windows apps

From `EbNautBits/src`, with Visual Studio 2022 (x64 Native Tools prompt):

```
rc /fo app.res app.rc
cl /O2 /D_CRT_SECURE_NO_WARNINGS /Fe..\EbNautBits.exe gui.c ebcore.c proto.c app.res user32.lib gdi32.lib comdlg32.lib advapi32.lib comctl32.lib /link /SUBSYSTEM:WINDOWS
cl /O2 /D_CRT_SECURE_NO_WARNINGS /Fe..\ebnaut-bits.exe cli.c ebcore.c
```

or MinGW gcc: `gcc -std=gnu99 -O2 -o EbNautBits.exe gui.c ebcore.c proto.c app.rc -mwindows -lgdi32 -lcomdlg32 -ladvapi32 -lcomctl32`

## Credits

`ebcore.c` is a port of the encode path of ebnaut.c v1.1 by Paul Nicholson (BSD licence; the notice is kept in the source).
