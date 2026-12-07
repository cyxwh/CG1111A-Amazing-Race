# CG1111A A-maze-ing Race: mBot maze runner

[![Compile sketches](https://github.com/cyxwh/CG1111A-Amazing-Race/actions/workflows/compile.yml/badge.svg)](https://github.com/cyxwh/CG1111A-Amazing-Race/actions/workflows/compile.yml)

An mBot that drives itself through a walled maze without touching the walls. At each waypoint it reads the colour of the paper under it and makes the turn that colour stands for. Built for **CG1111A Engineering Principles and Practice I** at NUS (AY2026/27 Semester 1) by a team of four.

| ![Top view](docs/images/top.jpg) | ![Left side: IR sensor](docs/images/left.jpg) | ![Right side: ultrasonic sensor](docs/images/right.jpg) |
|:-:|:-:|:-:|
| Top view | Left: self-built IR proximity sensor | Right: ultrasonic sensor |

## Demo

<div align="center">

<a href="docs/media/demo-run-1.mp4"><img src="docs/media/demo-run-1.gif" width="240" alt="The mBot running the maze at the final demo (4× speed)"></a>

*Final demo, 11 Nov 2026 (4× speed). Full-speed videos: [run 1](docs/media/demo-run-1.mp4) · [run 2](docs/media/demo-run-2.mp4)*

</div>

## Highlights

- **Both walls are sensed.** The Makeblock ultrasonic sensor watches the right wall. A self-built IR proximity sensor (LTE-302 emitter + LTR-301 phototransistor) watches the left wall.
- **Ambient IR cancelled in software.** Every IR reading is *emitter off − emitter on*, averaged over three pairs, so one threshold works under different room lighting.
- **Two custom sensors, four pins.** One HD74LS139 2-to-4 decoder switches the IR emitter (through an L293D, since the decoder can only sink 8 mA) and the red, green and blue LEDs, using just two mCore pins.
- **Colour detection by ratios.** Each LED reading is divided by a white baseline taken at power-on, then matched to the nearest of six reference colours. Two extra rules separate the hard pairs (red/orange, green/light blue).
- **Reliability where it matters.** A colour is accepted only when two rounds agree. Red vs orange gets a 5-round majority vote, because confusing them turns a 180° into a 90°. In both demo runs the robot read every colour correctly.
- **Measured double turn.** At a light-blue waypoint the robot measures the far wall before turning, and scales the drive into the next grid so it stops centred.
- **Every circuit value is worked out.** Resistor choices come from datasheet limits, with the current through each part checked (see [design notes](docs/design.md#52-resistor-choice)).

## The task

The maze is a grid of 27 cm cells with walls on some sides. A **black strip** on the floor marks a waypoint, and the paper colour at that waypoint gives the next move:

| Colour | Move |
|---|---|
| Red | Turn left 90° |
| Green | Turn right 90° |
| Orange | 180° turn in the same cell |
| Pink | Left, forward one cell, left |
| Light blue | Right, forward one cell, right |
| White | End of maze: stop and play a tune |

Some cells are missing a wall; the robot must keep going straight there.

## How it works

```mermaid
flowchart TD
    A[Power on: measure white baseline] --> B{Black strip under<br>both line sensors?}
    B -- yes --> C[Stop and read the colour]
    C --> D[Do the move for that colour]
    D --> B
    B -- no --> F[Read right ultrasonic and left IR]
    F --> G{First match wins}
    G -- right wall < 5.8 cm --> H1[Pivot left]
    G -- IR > 150 --> H2[Pivot right]
    G -- IR > 76 --> H3[Curve right]
    G -- otherwise --> H4[Drive straight]
    H1 & H2 & H3 & H4 --> B
```

The black strip always wins. Otherwise each ~10 ms loop makes one small wall correction. The IR side has two levels: a gentle curve for the normal case, and a pivot only when the robot is about to touch the wall. A missing wall gives no echo (ultrasonic) or an IR difference near 0, so the robot simply drives straight.

Turns are timed in-place spins (540 ms for 90°, 1080 ms for 180°). For a 180° turn the robot checks the right-wall distance first and spins away from the nearer wall.

The full design, with circuits, resistor calculations, calibration data and the problems we ran into, is in **[docs/design.md](docs/design.md)**.

## Hardware

| Part | Where | mCore port / pin |
|---|---|---|
| mBot (mCore, ATmega328P) with two DC motors | — | M1 left, M2 right |
| Makeblock line follower | Under the chassis, front | Port 1 |
| Makeblock ultrasonic sensor | Right side, set inwards from the edge | Port 2 (D10) |
| IR proximity sensor: LTE-302 + LTR-301 | Left breadboard | Port 4 S2 = A1 |
| Colour sensor: red, green, blue LEDs + LDR | Under the chassis, inside a black card chimney | Port 4 S1 = A0 |
| HD74LS139 2-to-4 decoder | Colour breadboard | Port 3 S1 = A2 (1A), S2 = A3 (1B) |
| L293D (IR emitter driver) | IR breadboard | driven by decoder output Y0 |

| Decoder output | Device switched on | Resistor |
|---|---|---|
| Y0 | IR emitter (through L293D) | 82 Ω (detector: 8.2 kΩ) |
| Y1 | Green LED | 550 Ω |
| Y2 | Blue LED | 270 Ω |
| Y3 | Red LED | 806 Ω |
| — | LDR divider (to GND) | 100 kΩ |

| ![IR / L293D breadboard](docs/images/ir-board.jpg) | ![Colour / 74LS139 breadboard](docs/images/colour-board.jpg) |
|:-:|:-:|
| IR emitter, detector and L293D | Decoder, LEDs and LDR |

Wiring diagram: [docs/images/circuit-tinkercad.png](docs/images/circuit-tinkercad.png). It is the design-stage drawing, so its LED and LDR resistor values differ from the robot; the tables above are the parts actually fitted.

## Build and run

The sketches need the **MakeBlock Drive Updated** library (provides `MeMCore.h`) and the Arduino AVR core. The mCore programs as an Arduino Uno.

```bash
arduino-cli core install arduino:avr
```

```bash
arduino-cli lib install "MakeBlock Drive Updated"
```

```bash
arduino-cli compile --fqbn arduino:avr:uno src/final
```

```bash
arduino-cli upload --fqbn arduino:avr:uno -p /dev/cu.usbserial-XXXX src/final
```

In the Arduino IDE: install the same library from the Library Manager, open `src/final/final.ino`, select **Arduino Uno** and upload.

To run it:

1. Place the robot on **white paper** and switch it on. It measures the white baseline for the colour sensor. If it is not on white, it flashes red and beeps until it is.
2. Put it in the maze. It runs until it reaches the white waypoint.

### Calibrating on a new maze

Two switches at the top of `final.ino` turn it into a calibration tool:

- `MOTORS_ON 0` keeps the motors still but reads every sensor. The mCore's LEDs show which wall is too close (green = left/IR, blue = right/ultrasonic, cyan = both).
- `SERIAL_MONITOR_ON 1` prints the ambient level, raw signals, ratios and chosen colour at 9600 baud. Set it back to 0 for runs: printing slows the loop enough to overshoot the black strip.

The colour references and the red/orange and green/light-blue split values are in the parameter block at the top of the sketch. [Design notes §7.2](docs/design.md#72-colour-calibration-procedure) describes how we measured them.

## Repository layout

```
src/final/              the sketch that ran at the demo
checkpoints/            earlier versions, kept to show how the design developed
  checkpoint1/            straight driving and timed turns
  movement_cp2_v2/        wall following that passed Checkpoint 2 (base of the final code)
  movement_cp2_v3/        proportional ultrasonic steering, written after CP2 (not used)
  checkpoint3/            colour sensing and turns
tools/                  bench-test sketches for the custom circuits
  detector_test/          first bring-up of both circuits
  ir_test/                cycle the decoder outputs and print IR readings
  ir_check/               hold the emitter on/off for multimeter checks of the L293D
docs/design.md          full technical write-up
docs/images/            photos and wiring diagram
docs/media/             demo videos (sound removed)
```

Every sketch is compiled on each push by GitHub Actions ([compile.yml](.github/workflows/compile.yml)).

## Development notes

A few problems that shaped the final design (all in [design notes §9](docs/design.md#9-difficulties-and-how-we-overcame-them)):

- **IR sensor gave no response.** The bench-test sketches in `tools/` narrowed the fault to the emitter side, and replacing the L293D fixed it. A later reading of about 800 with no wall present came from emitter light reaching the detector directly. We fixed it with a black shield around the emitter.
- **Zig-zag off the left wall.** When every correction was an in-place pivot, the robot zig-zagged. A curve-while-driving correction, with the pivot kept only for emergencies, fixed it.
- **Red vs orange drift.** Their green ratios differ by only 60–100 counts and shift between sessions. We decided on the green channel alone, re-measured the split each session, and on demo day added the 5-round vote.

### What I would change

The demo code is kept exactly as it ran, because the robot was taken apart before a rewrite could be tested. Next time I would:

- **Make tuning safer.** Turn the remaining magic numbers (the nudge speed drop of 55, the drive-time trims) into named constants, and make all tuned values `const`.
- **Calibrate the IR side too.** Set the IR thresholds relative to a reading taken at the start square, the same way the white baseline already works for colour.
- **Replace timed turns.** Use a gyro or compass so a turn ends at an angle. Timed turns drift with battery level and floor grip.
- **Split the main loop.** Separate `loop()` into a calibration loop and a run loop.

## Team

| Member | Main contributions |
|---|---|
| Chen Yixin ([@cyxwh](https://github.com/cyxwh)) | Designed and built both sensor circuits; wrote most of the final code and the Checkpoint 2 and bench-test sketches |
| Chen Yixin | Assembled the main body; made the colour-sensor cover and the IR light shield; part of the final code |
| Chen Yu-Fang | Assembled the full mBot; proposed the white-baseline idea; reviewed the code and suggested many bug fixes |
| Chen Yuming | Ultrasonic sensor mount and RJ25 adapter layout; circuit integration; part of the final code |

## Academic integrity

This repository documents finished coursework. If you are taking CG1111A, follow your module's policy on using other people's work.
