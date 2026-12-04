# Design notes

This is the technical write-up of the robot, adapted from our team report (CG1111A, AY2026/27 Sem 1). The [README](../README.md) is the short version; this file covers each subsystem in detail, with the numbers we measured and why each choice was made.

Our mBot drives the maze with the Makeblock ultrasonic sensor on the **right**, a self-built IR proximity sensor on the **left**, and a self-built LDR colour sensor underneath. Both custom sensors share one HD74LS139 2-to-4 decoder, so they need only four mCore signal pins.

## 1. mBot overview and photos

The robot is a stock mBot with four sensors: the line sensor and ultrasonic sensor on the digital ports, and our two custom sensors on the two analog ports through RJ25 adapters.

| Sensor | Position | mCore port / pins | Purpose |
|---|---|---|---|
| Line sensor | Under the chassis, in front of the caster | Port 1 | Detect the black strip at each waypoint |
| Ultrasonic sensor | Right side, mounted inwards | Port 2, S2 = D10 | Distance to the right wall |
| IR proximity sensor (LTE-302 + LTR-301) | Left side breadboard | Port 4 S2 = A1 (detector) | Distance to the left wall |
| Colour sensor (R/G/B LEDs + LDR) | Under the chassis, inside a black chimney | Port 4 S1 = A0 (LDR) | Read the paper colour at a waypoint |
| HD74LS139 decoder | Bottom breadboard | Port 3 S1 = A2 (1A), S2 = A3 (1B) | Switch the IR emitter and the three LEDs |

Photos 1–8 show the finished robot; the breadboard wiring is Figure 1 in Section 5.1.

| ![Top view](images/top.jpg) | ![Left side](images/left.jpg) | ![Right side](images/right.jpg) |
|:-:|:-:|:-:|
| Photo 1. Top view | Photo 2. Left side (IR breadboard) | Photo 3. Right side (ultrasonic sensor) |
| ![Rear](images/rear.jpg) | ![Underside with cover](images/underside-cover.jpg) | ![Underside, cover removed](images/underside-open.jpg) |
| Photo 4. Rear: RJ25 adapters | Photo 5. Underside with the black card cover | Photo 6. Underside, cover removed |

| ![IR breadboard](images/ir-board.jpg) | ![Colour breadboard](images/colour-board.jpg) |
|:-:|:-:|
| Photo 7. IR / L293D breadboard | Photo 8. Colour / 74LS139 breadboard |

## 2. Overall maze-solving algorithm

The main loop gives the black strip absolute priority: the robot only turns after it has stopped on a strip and decoded the colour, and otherwise it drives straight with one small wall correction per loop.

```text
setup:    set decoder pins as outputs; select the green LED (IR emitter off)    wait 1.5 s    measure the white signal; beep and retry until the robot is on whiteloop:    if both line sensors see black:        stop        colour = detectColour()        show colour on the on-board LEDs        red        -> turn left 90°        green      -> turn right 90°        orange     -> 180° spin away from the nearer wall        pink       -> left, forward 830 ms, left        light blue -> d = far-wall distance                      right, forward 780 ms x (d - 10.5) / 27, right        white      -> stop, play tune, stay still forever        go to next loop    right = ultrasonic distance in cm (999 if no echo)    ir    = readIR()            // ambient minus emitter-on reading    if right < 5.8:       pivot left    else if ir > 150:     pivot right    else if ir > 76:      curve right    else:                 drive straight

```

```mermaid
flowchart TD
    A[Power on: measure white baseline] --> B{Black strip under<br>both line sensors?}
    B -- yes --> C[Stop and read the colour<br>2 rounds must agree; red/orange: 5-round vote]
    C --> D{Colour}
    D -- red --> E1[Left 90°]
    D -- green --> E2[Right 90°]
    D -- orange --> E3[180°, away from the nearer wall]
    D -- pink --> E4[Left, 1 grid, left]
    D -- light blue --> E5[Right, measured drive, right]
    D -- white --> E6[Stop, play tune, end]
    B -- no --> F[Read right ultrasonic and left IR]
    F --> G{First match wins}
    G -- right wall < 5.8 cm --> H1[Pivot left]
    G -- IR > 150 --> H2[Pivot right]
    G -- IR > 76 --> H3[Curve right]
    G -- otherwise --> H4[Drive straight]
    E1 & E2 & E3 & E4 & E5 & H1 & H2 & H3 & H4 --> B
```

The light-blue double turn also measures the far wall before turning (Section 4.3), and the white branch never returns, so the robot stays still at the end.

## 3. Movement: straight-line driving and turns

All motions are open-loop and timed, with each timing tuned on the lab mazes; straight driving is held by a fixed motor trim plus the wall-following corrections in Section 4.

**Straight-line driving.** The left motor is mounted mirrored, so it runs with a negative speed to go forward. The two motors are not identical, so we trimmed their PWM values until the robot ran straight with no wall correction: left = 245, right = 255 (out of 255). The pair was tuned on a straight corridor with wall correction switched off. Driving near full speed also shortens the run time.

**Turns.** Every turn is an in-place spin (both wheels at speed 150 in the same motor direction, so the wheels turn in opposite directions), then a stop and a 10 ms pause so momentum does not carry into the next motion.

| Colour | Action | Implementation | Tuned time |
|---|---|---|---|
| Red | Left 90° | `turnLeft()` | 540 ms |
| Green | Right 90° | `turnRight()` | 540 ms |
| Orange | 180° in the same grid | `uTurn()`, spin direction chosen from the right-wall distance | 1080 ms |
| Pink | Left, forward one grid, left | `doubleLeftTurn()` | 540 ms + 830 ms + 540 ms |
| Light blue | Right, forward one grid, right | `doubleRightTurn()`, forward time from the far-wall reading | 580 ms + measured + 580 ms |

The 180° spin started as 2 × turningTime, but it turned too far at orange waypoints, so it was given its own parameter and re-tuned (1050 ms, then 1080 ms). It ended up equal to 2 × 540 ms, but stays a separate parameter so either time can be re-tuned alone. The 90° time itself went from 565 ms at Checkpoint 1 and 560 ms at Checkpoint 2 through several values on the final maze before settling at 540 ms. At light-blue waypoints the 540 ms right spins fell short of 90°, so the double right turn has its own time per spin; 580 ms gave a square turn.

**Smart U-turn.** A spin in a narrow grid can clip a wall with the rear of the chassis. Before spinning, `uTurn()` reads the right wall: if the right wall is closer than 10.5 cm (robot right of centre), or reads above 30 cm (missing wall or bad echo), it spins left; otherwise it spins right. This makes the spin swing away from the nearer wall.

**Second grid of a double turn.** There is no black strip in the second grid, so the forward drive is hard-coded. For light blue we improved this with the ultrasonic sensor (see Section 4.3); for pink the IR sensor cannot range that far, so a fixed 830 ms is used.

**End of maze.** When the colour under the strip is white, the robot stops the motors, plays a six-note tune (G4–C5–E5–G5–E5–G5) on the buzzer, and enters an infinite empty loop so it stays completely stationary.

## 4. Wall following (ultrasonic right, IR left)

The robot drives straight by default and only corrects when one wall is too close; each loop takes one action, chosen by a fixed priority, and the loop runs roughly every 10 ms.

### 4.1 Decision rule

| Priority | Condition | Action | Function |
|---|---|---|---|
| 1 | Right wall < 5.8 cm (ultrasonic) | Short pivot left (wheels at 190 / 200, 1 ms) | `nudgeLeft()` |
| 2 | IR difference > 150 (almost touching left wall) | Short pivot right | `nudgeRight()` |
| 3 | IR difference > 76 (left wall too close) | Curve right while moving: left wheel 245, right wheel 120 | `veerRight()` |
| 4 | Neither wall too close, or a wall is missing | Drive straight at 245 / 255 | `moveForward()` |

The IR side has two levels. A soft curve (priority 3) keeps the robot moving forward, which avoids the zig-zag we saw when every correction was a pivot. A hard pivot (priority 2) is kept as an emergency for when the robot is about to touch the left wall, e.g. after a turn that ends at an angle.

**Missing walls.** A missing right wall gives no echo, so the ultrasonic function returns 999 cm, which never triggers a correction. A missing left wall gives an IR difference near 0. In both cases the robot simply keeps driving straight, as Rule 3 of the evaluation requires.

### 4.2 Ultrasonic ranging

We drive the sensor ourselves on D10 (trigger pulse of 10 µs, then `pulseIn` on the same pin) instead of the library call, so we can set the timeout.

**d = t_echo × 0.0343 cm/µs ÷ 2**

The echo timeout is 2000 µs, which covers 2000 × 0.0343 / 2 = 34.3 cm. That is more than the furthest a side wall can be inside a grid, and the loop never waits longer than 2 ms for an echo that is not coming. Pings are spaced at least 25 ms apart; between pings the last reading is reused. This stops a late echo from the previous ping being read as a near wall. The sensor is mounted a few centimetres inwards from the chassis edge, so it still reads above its 3 cm minimum when the robot touches the wall. With the robot centred, it reads about 10.5 cm.

### 4.3 Ultrasonic-assisted double right turn

At a light-blue waypoint the right side of the grid is open, so the ultrasonic sensor sees the far wall of the next grid, about one grid (27 cm) plus the centred distance (10.5 cm) away. Before turning, the robot takes the median of three pings with a longer 4000 µs timeout (68.6 cm range) and sets the forward time in proportion:

**t_forward = 780 ms × (d_far − 10.5) / 27**

If the reading is more than 8 cm away from the expected 37.5 cm, it is not trusted and a fixed time is used. This makes the robot stop centred in the second grid even when it started off-centre.

### 4.4 Development history

| Version | Approach | Result |
|---|---|---|
| First CP2 sketch (27–28 Oct) | In-place pivots (20 ms each) away from a wall that is too close, plus a rule pulling the robot back towards the right wall | Turned too sharply and kept too far from the left wall; the pull-back rule was removed and status LEDs were added |
| CP2 v2 (`movement_cp2_v2`) | Short pivots (5 ms) away from whichever wall is too close; status LEDs; IR threshold 100 | Passed Checkpoint 2; used as the base of the final code |
| CP2 v3 (`movement_cp2_v3`) | Proportional curve on the ultrasonic side; pivots kept for the IR side and for emergencies | Written after feedback at Checkpoint 2 that our ultrasonic corrections looked jerky next to the smooth IR ones; not tested on the robot, not used |
| Final | v2 pivots + two-level IR (curve, then emergency pivot) | Used in the demo |

## 5. IR proximity sensor

The IR sensor measures how much the detector voltage drops when the emitter is switched on; subtracting the emitter-off reading removes ambient IR, so the same threshold works under different lighting.

### 5.1 Circuit

**Decoder.** HD74LS139 (one half used): 1G (pin 1) tied to GND so it is always enabled; 1A (pin 2) from A2, 1B (pin 3) from A3. The unused half is disabled by tying 2G (pin 15) to 5 V.

| A2 (1A) | A3 (1B) | Active output (LOW) | Device switched on |
|---|---|---|---|
| LOW | LOW | Y0 | IR emitter (through L293D) |
| HIGH | LOW | Y1 | Green LED |
| LOW | HIGH | Y2 | Blue LED |
| HIGH | HIGH | Y3 | Red LED |

**Emitter driver.** The decoder can sink only 8 mA, too little for a useful IR range, so Y0 drives input IN2 (pin 7) of an L293D. Output OUT2 (pin 6) connects to the emitter cathode; the anode goes through R_emitter to 5 V. When Y0 is LOW, OUT2 is LOW and current flows through the emitter. EN1,2 (pin 1), Vcc1 (pin 16) and Vcc2 (pin 8) are at 5 V; pins 4, 5, 12, 13 are GND; unused inputs and EN3,4 are tied to GND.

**Detector.** The LTR-301 phototransistor has its collector to 5 V through R_receiver and its emitter to GND. The collector node goes to A1. More IR makes the transistor conduct more, so the A1 voltage falls.

The emitter has a black shield around it (Photo 7) so that its light cannot leak sideways into the detector next to it; only light reflected from the wall should reach the detector. This matters: in one bench test we measured a difference of about 800 with no wall present, because emitter light was reaching the detector directly (the leads had most likely been bent towards each other). The detector is the clear part; the emitter is the one inside the shield.

![Breadboard wiring of the IR and colour sensor circuits](images/circuit-tinkercad.png)

Figure 1. Breadboard wiring of both custom circuits, from our Tinkercad design. Left: L293D, IR emitter and detector. Right: HD74LS139 decoder, LEDs and LDR. This is the design-stage drawing: it shows 1 kΩ for the three LED resistors and for R_LDR, but the resistors fitted on the robot are the ones listed in Sections 5.2 and 6.2.

### 5.2 Resistor choice

The emitter current is capped at its 50 mA continuous rating. At 50 mA the emitter forward voltage is about 1.5 V. By KVL around the emitter loop:

**R_emitter ≥ (5 V − V_F − V_OL) / 50 mA**

Taking V_OL = 0 V (worst case) gives R ≥ 70 Ω; we used the next standard value, 82 Ω, so the current stays below 50 mA even then. In practice the L293D output does not pull fully to 0 V (our `ir_check` bench sketch expects about 1 V on pin 6 with the emitter on), so the real current is lower.

| Quantity | Value |
|---|---|
| R_emitter | 82 Ω |
| Emitter current, worst case (V_OL = 0 V) | (5 − 1.5) / 82 ≈ 43 mA (≤ 50 mA) |
| L293D pin 6 expected by `ir_check`: emitter on / off | ≈ 1 V / > 3.5 V |
| Emitter current with pin 6 at 1 V | (5 − 1.5 − 1) / 82 ≈ 30 mA |
| R_receiver | 8.2 kΩ |

R_receiver = 8.2 kΩ. A larger value gives a bigger voltage swing for the same change in IR, but too large a value pulls A1 close to 0 V even with no wall nearby, leaving no room to detect one. At 8.2 kΩ the detector current is at most 5 V / 8.2 kΩ ≈ 0.6 mA, and on the bench the emitter-off reading was about 890 of 1023, so there is plenty of range for the drop as a wall gets closer.

### 5.3 Ambient IR compensation (software)

`readIR()` takes three paired samples and returns their mean:
1. Select a colour LED (Y1, green) so the emitter is off; wait 1.5 ms; read A1 → *ambient*.
1. Select Y0 so the emitter is on; wait 1.5 ms (the detector needs about 1 ms to settle); read A1 → *with IR*.
1. difference = ambient − with IR. A larger difference means a closer left wall; about 0 means no wall.

The decoder always has exactly one output LOW, so there is no all-off state. We return to Y1 (green LED) whenever the emitter is not needed: the colour LEDs sit inside the chimney under the robot, so they do not reach the side-facing detector. This also means the emitter is on only for the 1.5 ms sample windows, about 4.5 ms of each ~10 ms loop, rather than continuously.

One read costs about 9 ms (3 × 2 × 1.5 ms plus ADC time), which keeps the loop fast enough to react before the robot reaches the wall.

### 5.4 Thresholds

| Threshold | IR difference (ADC counts) | Meaning |
|---|---|---|
| `IR_TOO_CLOSE` | 76 | Left wall at about 2 cm: curve right |
| `IR_EMERGENCY` | 150 | Almost touching: pivot right |

The thresholds were tuned on the lab maze, with the status LEDs (Section 7.1) showing when a threshold was crossed. IR_TOO_CLOSE went from 120 (first measurement) to 100 for Checkpoint 2, then to 80 and finally 76 in the final code. IR_EMERGENCY = 150 was added on 10 Nov: with a single threshold the robot turned too far right every time it saw the left wall, so the gentle curve now handles the normal case and the pivot only the near-touching one.

## 6. Colour sensor

The colour sensor lights the paper with red, green and blue in turn and reads the reflected light with an LDR; each reading is divided by the white reading and matched to the nearest of six stored reference colours, with two extra rules for the pairs that are hard to separate.

### 6.1 Circuit

Three separate LEDs (not a common-cathode RGB lamp, since the decoder outputs are active-LOW): each anode goes to 5 V, and each cathode goes through its own resistor to a decoder output — green to Y1, blue to Y2, red to Y3. The LDR and R_LDR form a voltage divider (5 V → LDR → A0 → R_LDR → GND), so more reflected light gives a higher A0 voltage.

The three LEDs sit in a tight group right next to the LDR, all facing the floor (Photo 8). A black card cover is taped under the chassis with a small window over the LEDs and LDR; the window is lined with black paper, forming a short chimney, so room light does not reach the paper under the sensor (Photos 5 and 6).

### 6.2 LED resistor choice

Each decoder output may sink at most 8 mA. By KVL around one LED loop:

**R_min = (5 V − V_F − V_OL) / 8 mA**

With V_OL = 0.5 V (datasheet maximum) and typical datasheet V_F:

| LED | V_F (datasheet, typ.) | R_min | R used | Current (V_OL = 0.5 V) |
|---|---|---|---|---|
| Red | 1.9 V | 325 Ω | 806 Ω | 3.2 mA |
| Green | 3.2 V (at 20 mA) | 163 Ω | 550 Ω | 2.4 mA |
| Blue | 3.2 V (at 20 mA) | 163 Ω | 270 Ω | 4.8 mA |

The resistors used are 806 Ω (red), 550 Ω (green; 560 Ω was tried first) and 270 Ω (blue), all above R_min. V_F is a little lower at these small currents, so the real currents are slightly higher. Even in the worst case, with V_OL = 0 V, the largest current is the blue one at (5 − 3.2) / 270 ≈ 6.7 mA, still below the 8 mA limit.

R_LDR = 100 kΩ. More light lowers the LDR's resistance and raises the A0 voltage, since V_A0 = 5 V × R_LDR / (R_LDR + LDR resistance). With this large fixed resistor, white paper gives raw readings of roughly 600–900 counts, which corresponds to an LDR resistance of about 10–70 kΩ and sits well inside the ADC range.

### 6.3 Reading one colour

`readColourSignals()` makes one round of four readings:
1. Select Y0 (only the side-facing IR emitter is on, so no light under the robot); wait 100 ms; read A0 → *ambient*.
1. Red on, wait 50 ms, read A0; green on, wait 50 ms, read; blue on, wait 50 ms, read.
1. Each signal = LED reading − ambient, so light leaking past the cover cancels out.

The ambient wait is longer (100 ms) because the LDR recovers slowly when light goes away; with a shorter wait the first round read noticeably differently from later rounds.

Each signal is then expressed as a ratio of the white signal, scaled so white = 1000:

**r = 1000 × s_R / s_R(white),   g = 1000 × s_G / s_G(white),   b = 1000 × s_B / s_B(white)**

### 6.4 Classification

The ratio (r, g, b) is compared with six stored references, and the one with the smallest squared distance wins:

| Paper | r | g | b |
|---|---|---|---|
| White | 1000 | 1000 | 1000 |
| Red | 999 | 775 | 597 |
| Orange | 1037 | 870 | 607 |
| Pink | 1058 | 948 | 918 |
| Green | 390 | 953 | 853 |
| Light blue | 327 | 950 | 984 |

Two pairs are too close for a plain nearest-neighbour match, so we added a rule for each, based on which channel separated them most in our measurements:
- **Red vs orange** differ mainly in g. If the nearest match is either of them, g < 892 → red, otherwise orange (measured on 11 Nov: red 838–872, orange 911–933).
- **Green vs light blue** have almost the same g. If the nearest match is either, b − r < 575 → green, otherwise light blue (measured: green 458–487, light blue 663–688).

### 6.5 Making the decision reliable

`detectColour()` repeats rounds until it is sure:
- For most colours it returns once **two rounds in a row agree**, giving up after 5 rounds and using the last.
- If the first round says red or orange, it reads **5 more rounds and takes the majority**. The first round is left out of the vote because it reads slightly differently, and is used only to break a tie.

A red/orange mistake is the costliest (a 90° turn instead of a 180°), so it gets the extra rounds; other colours need only about 0.5 s at a waypoint. The detected colour is shown on the mCore's on-board RGB LEDs, which made testing much faster.

## 7. Calibration and robustness

Both custom sensors work on differences and ratios rather than raw readings, which removes most of the effect of ambient light, battery level and LED ageing; the remaining thresholds were measured on the finished robot and stored in the code before the demo.

### 7.1 Calibration mode

The final sketch has two compile-time switches:
- `MOTORS_ON 0` freezes the motors but keeps reading every sensor. The mCore's on-board LEDs show which wall is too close (green = IR/left, blue = ultrasonic/right, cyan = both), and the colour under the robot is printed. We used this to set the wall thresholds by hand-holding the robot at known distances.
- `SERIAL_MONITOR_ON 1` prints ambient, raw signals, ratios and the chosen colour. It is set to 0 for runs, because Serial printing slowed the loop enough for the robot to overshoot the black strip.

### 7.2 Colour calibration procedure
1. Finish the black card cover first, so calibration happens in the exact condition the robot runs in.
1. With the robot on each colour sample, record (r, g, b) ratios over many rounds and several positions on the paper.
1. Store the mean of each colour as its reference, rescaled so white is exactly 1000.
1. For red/orange and green/light blue, record the range of g and of b − r and put the split value in the gap between the ranges.
1. Repeat on other lab mazes and in other sessions; on 11 Nov the red/orange split had to be moved to 892, so it is re-checked every session.

At power-on the robot is placed on white paper and measures its white signal automatically; if any channel is below 50 counts (not on white) it flashes red and beeps until it is. No values are entered by hand at this point — the stored references and thresholds are fixed in the uploaded code.

### 7.3 Robustness measures

| Problem | Measure |
|---|---|
| Ambient IR changes across the lab | Emitter off/on difference (Section 5.3), 3 samples averaged |
| Ambient light reaching the LDR | Black card cover under the chassis, with a black-lined window over the sensor; ambient reading subtracted from each LED reading |
| LED brightness / battery drift | Every channel divided by the white signal measured at power-on |
| LDR slow response | 50 ms settle per LED, 100 ms after LEDs go off; first round excluded from the red/orange vote |
| Single bad colour reading | Two matching rounds required; 5-round majority vote for red/orange |
| Stray or missing ultrasonic echo | 2 ms timeout, 25 ms between pings, missing wall treated as “no correction” |
| Bad far-wall reading at light blue | Median of three pings; fall back to fixed time if more than 8 cm off |
| Loose parts | Short single-core jumper wires laid flat on both breadboards (Photos 7 and 8) |

Testing: the wall-following code was tuned on the lab mazes for Checkpoint 2, which it passed, and the full program was tested on the lab mazes from 4 to 11 Nov. The errors still seen in that period were occasional: a red paper read as orange, or a green paper read as light blue; they led to the vote and the b − r rule in Section 6. In the demo itself, neither of the two runs had a colour error.

## 8. Work division

| Member | Main role | Contributions |
|---|---|---|
| Chen Yixin ([@cyxwh](https://github.com/cyxwh)) | Sensor circuits, main software | Designed and built the IR and colour sensor circuits on both breadboards; wrote the main body of the final code and made most of the code changes during test runs; Checkpoint 2 sketches (v1–v3) and the IR bench-test sketches (`ir_test`, `ir_check`) |
| Chen Yixin (teammate) | Mechanical build, light shielding | Assembled the main body of the mBot; passed Checkpoint 1 together with Chen Yu-Fang; designed and made the black cover for the colour sensor and the black shield that stops light leaking into the IR detector; contributed part of the final code |
| Chen Yu-Fang | Assembly, code review | Assembled the complete mBot; passed Checkpoint 1 together with Chen Yixin (teammate); proposed the white-baseline idea used for colour detection; reviewed and refined many details of the final code; suggested fixes for many bugs found in testing |
| Chen Yuming | Ultrasonic sensor, layout | Built the ultrasonic sensor mounting, including the idea of setting it inwards from the chassis edge; designed and assembled the placement of the RJ25 adapters at the rear; key contributions to how the circuits were integrated on the robot; contributed part of the final code |

## 9. Difficulties and how we overcame them

The hardest problems were telling red from orange and keeping the robot off the left wall; both were solved by measuring first and changing the method, not just the threshold.

| Difficulty | Cause | Solution |
|---|---|---|
| Red and orange confused | Their ratios differ by only about 60–100 counts in g, and the readings drift between sessions (red 797–829 / orange 879–892 on one day, red 838–872 / orange 911–933 on 11 Nov) | Decide red/orange on g alone and re-measure the split each session. On demo day (11 Nov) the two were confused again, so we switched to a 5-round majority vote: slower at each red or orange waypoint, but neither demo run had a colour error |
| Green and light blue confused | Almost identical g ratio | Separate them on b − r, where the ranges are about 175 counts apart |
| First colour round different from the rest | The LDR recovers slowly after the LEDs switch off | 100 ms dark settle time; first round excluded from the vote |
| IR sensor gave no response on the bench (27 Oct) | The fault was on the emitter side: the detector read ≈ 0 when shorted and ≈ 1023 when covered, but the off/on difference stayed 0 even against white card | Wrote `ir_test` (cycle the decoder outputs, print off/on/diff) and `ir_check` (hold the emitter on or off for multimeter checks of L293D pin 6); replaced the L293D and re-checked it with `ir_check` |
| IR difference of about 800 with no wall | Emitter light reaching the detector directly; the leads had most likely been bent towards each other | Keep the two parts parallel; a black shield now sits around the emitter (Photo 7) |
| Zig-zag when correcting off the left wall | Every correction was an in-place pivot | Curve away while still driving forward; keep the pivot only for an emergency |
| Robot clipped a wall during the 180° turn | Spin direction did not depend on position | Spin away from the nearer wall, using the right-wall distance |
| Robot not centred after the second right turn of a light-blue waypoint | Fixed drive time, but start position varies | Drive time scaled by the far-wall distance measured before turning |
| Robot overshot the black strip | Serial printing slowed the loop | `SERIAL_MONITOR_ON 0` for every real run |
| Robot swung right just after a U-turn | The IR correction cut in as soon as the spin ended | Tried a 300 ms straight drive after each U-turn (10 Nov); the final version (11 Nov) leaves it out again |

## 10. Possible improvements

The demo ran `src/final/final.ino`, and we have left it unchanged: the robot has been taken apart, so a rewritten version could not be tested. These are the changes we would make next time.

| Area | Current code | Improvement |
|---|---|---|
| Hidden tuning numbers | `nudgeLeft()` and `nudgeRight()` lower both wheel speeds by a literal `55`. `doubleRightDriveTime()` falls back to `forwardTime - 100` and trims `20` ms off its result. | Move them into the parameter block at the top as named constants (e.g. `NUDGE_SPEED_DROP`), so every value tuned on the field is in one place. |
| Constants | Tuned values such as `turningTime`, `leftSpeed` and `IR_TOO_CLOSE` are plain `int` variables, although nothing changes them during a run. | Declare them `const`, so the compiler rejects an accidental change. |
| IR thresholds | `IR_TOO_CLOSE` (76) and `IR_EMERGENCY` (150) are fixed raw differences, which shift with battery level and emitter brightness. | Record the IR difference automatically at the start square, as is already done for the white baseline, and set both thresholds relative to it. |
| Timed turns | Turns are fixed spin times (540, 580 and 1080 ms), which drift as the battery runs down and with floor grip. | Add a gyro or compass module so that a turn ends at an angle rather than after a time. |
| Program structure | `loop()` holds both the calibration-mode branch and the run-mode logic. | Split it into `calibrationLoop()` and `runLoop()` so each part is shorter to read. |

## Source files

The demo runs `src/final/final.ino` (579 lines). The other sketches are the checkpoint versions and bench tests, kept to show how the design developed.

| File | Purpose |
|---|---|
| `src/final/final.ino` | Final run: wall following, colour detection, waypoint actions, end tune |
| `checkpoints/checkpoint1/` | Checkpoint 1: straight driving and timed turns |
| `checkpoints/movement_cp2_v2/` | Checkpoint 2 run (passed): pivots away from the nearer wall |
| `checkpoints/movement_cp2_v3/` | After Checkpoint 2: proportional steering on the ultrasonic side (not used) |
| `checkpoints/checkpoint3/` | Checkpoint 3: colour sensing and turns |
| `tools/detector_test/` | First bring-up test of both custom circuits |
| `tools/ir_test/` | Bench test: cycle decoder outputs, print IR readings, hold emitter on/off |
| `tools/ir_check/` | Bench test after replacing the L293D, switchable from the Serial Monitor |

Main functions in `final.ino`:

| Group | Functions |
|---|---|
| Motion | `moveForward`, `turnLeft`, `turnRight`, `uTurn`, `doubleLeftTurn`, `doubleRightTurn`, `nudgeLeft`, `nudgeRight`, `veerRight`, `celebrate` |
| Decoder | `selectY`, `shineIR`, `shineRed`, `shineGreen`, `shineBlue`, `irOff` |
| Ultrasonic | `pingUltrasonicCm`, `readUltrasonicCm`, `readFarWallCm`, `doubleRightDriveTime` |
| IR | `readIR` |
| Colour | `readColourSignals`, `calibrateWhite`, `readColourOnce`, `voteRedOrange`, `detectColour` |
| Control | `handleWaypoint`, `setup`, `loop` |
