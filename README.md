# CNC XY-Axis Pen Plotter

Autonomous 2-axis pen plotter with an offline AI toolpath studio.
Built for the **Programming for AI** course, Fall 2026, Section AI-C,
FAST-NUCES Islamabad.

![Full machine](docs/images/01_full_machine.jpg)

## Quickstart

Requires Python 3.9 or newer, and the Arduino IDE (for firmware flashing).

```bash
git clone https://github.com/Arqam-4/CNC-Pen_Plotter.git
cd CNC-Pen_Plotter/software
pip install -r requirements.txt
python cnc_plotter_studio.py
```

You should see the CNC Plotter Studio window open. That's the desktop app
used to turn an image, PDF, or text into G-code and stream it to the
plotter over USB.

## Overview

This is a 2040 V-slot aluminum-extrusion CNC XY pen plotter driven by an
Arduino Uno. A companion Python desktop app (**CNC Plotter Studio**)
converts images, PDFs, SVGs, text, handwriting, regressions, and small AI
games (Tic-Tac-Toe, maze solving) into G-code, then streams it to the
machine over USB.

| | |
|---|---|
| **Work envelope** | X: 0–230 mm, Y: 0–190 mm, strictly positive quadrant only |
| **Start position** | Always (0, 0) at power-on; the machine never accepts a negative X or Y move |
| **Controller** | Arduino Uno running `GrblServoCpp` (C++ port of Grbl 1.1f) |
| **Pen control** | `M3 S200` = pen UP (default at start) · `M3 S90` = pen DOWN |
| **Motors** | 2x NEMA-17 stepper motors (X and Y), 1x SG-90 servo (pen lift) |

The plotter always starts at work zero (0, 0) with the pen up. Every
exported job stays inside 0 ≤ X ≤ 230 mm and 0 ≤ Y ≤ 190 mm — negative or
out-of-bounds coordinates are rejected rather than clamped silently
into range.

## Key features

- Converts images, PDFs, SVGs, typed text, handwriting, and freehand
  drawings into G-code, so you don't hand-write toolpaths.
- 2-Opt path optimizer cuts pen-up travel by 21.3% over a plain
  Nearest-Neighbor ordering, so jobs finish faster.
- Job Estimator and an animated bed preview show distance, time, and the
  toolpath before anything is sent to the machine.
- Direct USB streaming with pause, resume, skip-line, and auto-resume
  after an Arduino reset, so a dropped connection doesn't ruin a job.

### Bonus offline AI modules

Beyond the core image/text-to-G-code pipeline, the Studio ships seven
extra modules, all generated and simulated fully offline:

1. **Calibration Test-Pattern Generator** — plots a 50 x 50 mm square
   with 70.71 mm diagonals, a circle, and a pen-lift gap check, to
   verify the machine's real-world scale and servo timing.
2. **AI Maze Generator + A\* Solver** — generates a random maze, then
   plots both the maze walls and the shortest path an A* search finds
   through it (with a pen-color swap between the two).
3. **Equation & CSV Regression Plotter** — plots X/Y axes, a CSV or
   typed data set as scatter points, and a `numpy`-fitted linear
   regression line over it.
4. **Page Composer** — lays out a logo/emblem and a block of text (for
   example a team heading and member names) together as one aligned,
   single-page job.
5. **Photo Hatch-Shading Mode** — renders shaded regions of a photo or
   3D-style image as density-modulated diagonal cross-hatching instead
   of flat fills.
6. **External .svg & .gcode Importer** — imports an existing vector
   `.svg` or a raw `.gcode` file directly as a single-stroke toolpath
   (no duplicate Canny-edge outlines), with the same 0–230 mm /
   0–190 mm bounds check applied to it.
7. **Minimax Tic-Tac-Toe** — an unbeatable Tic-Tac-Toe AI you play
   against on paper: the Studio plots the grid, then plots its move
   after each of yours.

## Prerequisites

| Tool | Version | Check it's installed |
|---|---|---|
| Python | 3.9 or newer | `python --version` |
| Arduino IDE | 2.x | `arduino-cli version` (or open the IDE) |
| pip | any recent | `pip --version` |

Optional, only if you want PDF import in the Studio: `PyMuPDF` or
`pypdfium2` (either is enough, both are in `requirements.txt`).

## Installation

```bash
git clone https://github.com/Arqam-4/CNC-Pen_Plotter.git
cd CNC-Pen_Plotter/software
pip install -r requirements.txt
```

Check it worked:

```bash
python cnc_plotter_studio.py --help
```

This should print the command-line options (`--send`, `--serial-port`,
etc.) without errors.

## Usage

| Task | Command |
|---|---|
| Open the Studio GUI | `python cnc_plotter_studio.py` |
| Stream a G-code file directly over USB | `python cnc_plotter_studio.py --send drawing.gcode --serial-port /dev/ttyUSB0` |
| Pause / resume while streaming | Press `P` or `Space` in the terminal, or use the GUI's Pause button |

## Configuration

These are the machine constants used by the Studio when generating
G-code (set in `software/cnc_plotter_studio.py`, near the top of the file):

| Setting | Default | What it changes |
|---|---|---|
| `MAX_X_MM` | 230.0 | Maximum X travel (mm); jobs are clamped to this |
| `MAX_Y_MM` | 190.0 | Maximum Y travel (mm); jobs are clamped to this |
| `PEN_UP_S` | 200 | Servo PWM value for pen-up (`M3 S200`) |
| `PEN_DOWN_S` | 90 | Servo PWM value for pen-down (`M3 S90`) |
| `PEN_WAIT_SECONDS` | 0.55 | Dwell time after a pen up/down move, before the next travel |
| `MAX_REQUESTED_FEED_MM_MIN` | 1000.0 | Feed rate cap requested in G-code |
| `GRBL_AXIS_MAX_MM_MIN` | 500.0 | Real GRBL `$110`/`$111` axis speed cap, used for time estimates |

## Team (Section AI-C)

| Name | Roll No. | Role |
|---|---|---|
| Muhammad Arqam Ghayour | 25I-0006 | Leader |
| Muhammad Hammad Dar | 25I-3003 | Member |
| Ali Manzar | 25I-0010 | Member |
| Haider Ali | 25I-0070 | Member |
| Abdullah Bhutta (M. Abdullah) | 25I-0125 | Member |

## Repository structure

```
CNC_Pen_Plotter/
├── README.md                  This file
├── firmware/                  Arduino library: GrblServoCpp (C++ Grbl port)
│   ├── src/                   Firmware source (.cpp / .h)
│   ├── examples/grblUpload/   Sketch to compile and flash onto the Uno
│   └── README.md              Firmware-specific notes
├── software/                  Desktop companion app
│   ├── cnc_plotter_studio.py  Image/PDF/text to G-code studio + USB streamer
│   └── requirements.txt       Python dependencies
├── cad/
│   └── stl/                   3D-printed parts (10 STL files)
├── docs/
│   ├── report/                Final project report (PDF)
│   ├── images/                Build photos and wiring diagram
│   └── demo/                  Demonstration_Video.mp4
```

## Hardware

### Mechanical frame

- 2020/2040 V-slot aluminum extrusion rails (400 mm)
- 2x NEMA-17 stepper motors, 1.8°/step, 6-wire, 12–24 V
- 1x SG-90 servo motor, 360° rotation (pen lift)
- GT2 20-tooth aluminum timing pulleys for stepper motors
- GT2 20-tooth timing idler pulleys with bearing
- GT2 6 mm fiberglass-reinforced timing belt
- 3D-printer-style POM V-slot wheels with 625zz bearings
- M5 round aluminum standoff spacers
- M5 eccentric nut spacers for V-wheel preload
- L-shaped 2020 profile corner bracket mounts

### Fasteners

- Round socket Allen head screw bolts (M5, various lengths)
- M5 hex nuts (self-tightening)
- M3 Phillips pan head screws
- M4 Phillips pan head screws
- Round socket button head cap screws
- T-nuts for 2020/2040 V-slot profiles (M4 and M5)
- M3 hex nuts

### Electronics

- Arduino Uno
- CNC Shield v3.0
- 2x A4988 stepper motor driver modules with heatsink
- 12V 3A SMPS power adapter, 5.5 mm DC jack
- DC-005 DC jack female socket, PCB mount
- Woven nylon cable sleeve, 10 mm, 1 m (wire management)
- Jumper wires strip, hole-to-hole, 20 cm
- DC 5V 30x30x10mm mini cooling fan

## 3D-printed CAD parts

All custom parts were 3D printed and are provided as STL files in
[`cad/stl/`](cad/stl/).

| STL file | Role |
|---|---|
| `Base Plate Top.stl` | Frame rail anchor (top) |
| `Base Plate Bottom.stl` | Frame rail anchor (bottom) |
| `X motor plate.stl` | X-axis stepper mount |
| `X pulley plate.stl` | X-axis opposing idler pulley mount |
| `Intersection Top.stl` | Couples the X and Y carriage (top) |
| `Intersenction Bottom.stl` | Couples the X and Y carriage (bottom) |
| `Pen Holder Base Plate.stl` | Pen and SG-90 servo holder (base) |
| `Pen Holder Z Plate.stl` | Pen and SG-90 servo holder (Z plate) |
| `Clip 1.stl` | GT2 belt tension clip |
| `Clip 2.stl` | GT2 belt tension clip |

## Wiring

![CNC Shield wiring diagram](docs/images/06_wiring_diagram.jpg)

- X and Y stepper motors connect to the X and Y driver slots on the CNC
  Shield, each with an A4988 driver installed.
- The SG-90 pen servo signal wire connects to the Z-axis header on the
  shield; servo power comes from the shield's 5V/GND rail.
- The shield is powered from a 12V 3A SMPS through its screw terminal.
- The CNC Shield sits on top of the Arduino Uno. Flashing the firmware
  (below) is done through the Uno's USB port before the shield is
  stacked on, or with the shield's motor power disconnected.

## Firmware: GrblServoCpp

The Arduino Uno runs [`GrblServoCpp`](firmware/), a C++11 port of a
servo-enabled Grbl 1.1f, built as an Arduino library so it installs and
compiles like any other library.

**To flash it:**

1. Open the Arduino IDE.
2. **Sketch → Include Library → Add .ZIP Library…** and select the
   `firmware/GrblServoCpp` folder (zipped), or copy the folder directly
   into your Arduino `libraries/` directory.
3. Select **Arduino Uno** under **Tools → Board → Arduino AVR Boards**.
4. Open **File → Examples → GrblServoCpp → grblUpload**.
5. Select the correct **Port**, then click **Upload**.

Full details, including the project's pen-up/pen-down G-code convention
and build/verification notes, are in [`firmware/README.md`](firmware/README.md).

**Manual jogging (in UGS):** to nudge the pen by hand instead of running a
full job, send these directly from Universal Gcode Sender's command line:

```
$J=G21G91X10F5000   # jog +10 mm on X
$J=G21G91Y10F5000   # jog +10 mm on Y
```

Use a negative value (e.g. `X-10`) to jog the other way, as long as the
resulting position stays within 0–230 mm (X) and 0–190 mm (Y) — the
machine will not move to a negative X or Y position.

## Software: CNC Plotter Studio

[`software/cnc_plotter_studio.py`](software/cnc_plotter_studio.py) is the
desktop app used to generate and stream G-code. See [Quickstart](#quickstart)
above for setup.

**Software pipeline:**

1. **Input** — image (JPG/PNG/BMP), single-page PDF, typed text, freehand
   drawing, or a Tic-Tac-Toe game.
2. **Vectorize** — Canny edge detection, Zhang-Suen skeleton thinning, or
   direct glyph/vector paths for text and games.
3. **Optimize** — Y-flip to work-zero origin, then Nearest-Neighbor +
   2-Opt local search to shorten pen-up travel.
4. **Simulate** — job time/distance estimate and an animated preview on a
   230 x 190 mm virtual bed.
5. **Stream** — G-code is exported for Universal Gcode Sender (UGS), or
   streamed directly over USB serial with pause/resume support.

**Direct USB streaming from the terminal:**

```bash
python cnc_plotter_studio.py --send drawing.gcode --serial-port /dev/ttyUSB0
```

## Build photos

| | |
|---|---|
| ![Stepper motor mount](docs/images/02_stepper_mount.jpg) | ![Pen holder](docs/images/03_pen_holder.jpg) |
| NEMA-17 stepper mount with GT2 pulley | Pen holder with SG-90 servo and binder-clip paper grip |
| ![XY carriage](docs/images/07_xy_carriage.jpg) | ![Y-axis base](docs/images/04_y_axis_base.jpg) |
| XY carriage intersection | Y-axis base assembly |

![Assembled plotter, side view](docs/images/05_full_machine_side.jpg)

## Demo video

[Watch the demo video](docs/demo/Demonstration_Video.mp4)

## Project report

The full final project report (hardware BOM, software pipeline, test
results, and challenges) is in
[`docs/report/i250006_Group-11_AI-C_Report.pdf`](docs/report/i250006_Group-11_AI-C_Report.pdf).

## Verified results

- Calibration pattern: exact 50.00 x 50.00 mm square, 70.71 mm diagonals
- 2-Opt path optimization: 21.3% pen-up travel reduction vs. Nearest-Neighbor
- 10/10 automated test suites passed (Minimax, A* search, CSV regression,
  AST security, Web Dashboard routes)
- Work envelope clamped and verified: 0 ≤ X ≤ 230 mm, 0 ≤ Y ≤ 190 mm

## Troubleshooting

| Problem | Fix |
|---|---|
| Studio window doesn't open, `ModuleNotFoundError` | Run `pip install -r requirements.txt` inside the `software/` folder again; make sure you're using the same Python you installed the packages into. |
| `--serial-port` fails to connect | Confirm the Uno's port name (`/dev/ttyUSB0` on Linux, `COMx` on Windows), and close UGS or the Arduino IDE's Serial Monitor first — only one program can hold the port at a time. |
| PDF import fails | Install `PyMuPDF` or `pypdfium2` (`pip install PyMuPDF`); only one of the two is required. |
| Pen drags instead of lifting between strokes | Check the `PEN_UP_S` / `PEN_DOWN_S` servo values and `PEN_WAIT_SECONDS` dwell in `cnc_plotter_studio.py` against your servo's actual horn travel, and re-check the pen holder's clearance. |

## Contributing

This was a team course project and isn't actively maintained as an open
contribution target, but issues and pull requests are welcome. To
propose a change: fork the repo, make your change in `software/` or
`firmware/`, and open a pull request describing what you tested it on
(OS, Python version, and whether you ran it on physical hardware).

## Roadmap

- Install X/Y limit switches for `$H` homing
- Add closed-loop camera verification for automated alignment

## License

No license file is included in this repository. The `firmware/GrblServoCpp`
folder is a port of Grbl and carries its own GPL-3.0-or-later terms; see
[`firmware/COPYING`](firmware/COPYING) for the full text. All other code and
assets in this repository default to standard copyright (all rights
reserved) unless you add a LICENSE file.
