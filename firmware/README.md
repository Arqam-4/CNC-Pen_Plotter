# GrblServoCpp

This is an AVR C++11 port of the supplied servo-enabled Grbl 1.1f firmware for a classic Arduino Uno with an ATmega328P. CNC Plotter Studio generates jobs on the computer. Universal Gcode Sender (UGS) sends them over USB. The Uno interprets the jobs, generates step pulses and controls the pen servo.

## Verify the firmware in Arduino IDE

1. Select **Sketch → Include Library → Add .ZIP Library…** and choose **GrblServoCpp.zip**.
2. Select **Arduino Uno** from the **Arduino AVR Boards** package.
3. Open **File → Examples → GrblServoCpp → grblUpload**.
4. Click **Verify** (the checkmark). This compiles and links the firmware with the board disconnected.

The example's unique header, `GrblServoCpp.h`, selects this library when the original Grbl library is also installed. Grbl supplies its own entry point in `src/main.cpp`. The other example, `grblWrite_BuildInfo`, is the upstream standalone EEPROM identification utility.

## Project configuration

The team's working convention is a pen-up start at work zero (0, 0), X from 0 through 230 mm and Y from 0 through 190 mm. Studio's pen-up command is `M3 S200`. Its pen-down command is `M3 S90`. Studio requests pen up before the first XY move. Physical horn position, pen clearance and work zero are bench checks.

The supplied board configuration, pin assignments, PWM mapping, motion settings defaults and EEPROM format are carried over from the C firmware. With blank EEPROM the generic X and Y travel defaults are each 200 mm and soft limits are disabled. The controller loads valid saved settings on startup. Read the live `$$` configuration and confirm it agrees with the usable travel and homing arrangement before relying on controller boundary enforcement. Jobs opened directly in UGS bypass the Studio exporter's checks.

## Source changes

All 18 firmware implementation files in `src/` compile as C++. The port uses native C++ booleans, typed null pointers, read-only input buffers and explicit switch fall-throughs. Public firmware functions keep C linkage for compatibility. The EEPROM byte-copy routines retain the supplied checksum rule, including its treatment of a nonzero previous checksum. The firmware does not use dynamic allocation or exceptions for the motion path.

## Build and comparison

The builds used Arduino CLI 1.3.1, Arduino AVR Boards 1.8.8, the Arduino AVR GCC 7.3.0 toolchain and the `arduino:avr:uno` target.

| Main sketch | Program storage | Static RAM |
| --- | ---: | ---: |
| Supplied C firmware | 30,050 bytes | 1,633 bytes |
| C++ port | 30,042 bytes | 1,633 bytes |

The C++ edition leaves 415 of the Uno's 2,048 SRAM bytes for the stack and other runtime use. The supplied C program and the C++ program were also built separately with their respective AVR compilers. The C++ build passed without the permissive-language flag.

The Arduino-built images were exercised with the same ATmega328P simulation. Comparison covered build information, settings, modal state, both 10 mm incremental jogs, absolute travel, a two-stroke drawing, pen commands and dwell, and an invalid G-code word. Both produced the same checked responses, final coordinates, step pulse counts and servo compare values. Each build read the other's saved travel settings and work offset. The test EEPROM images matched byte for byte.

For the motion comparison, the simulator supplied the first Timer1 compare event at a zero compare value for both programs. Subsequent events came from the simulated timer. Physical cold-start stepping, servo mechanics, limit switches and paper accuracy require a test on the plotter.

## Attribution

The original Grbl and Atmel source notices and Arduino example notices are included. The Grbl source identifies the original authors and its GPL-3.0-or-later terms. The full GPL version 3 text is included in `COPYING`. The C++ port is dated 29 November 2026.
