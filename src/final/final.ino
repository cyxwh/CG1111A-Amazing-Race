#include <MeMCore.h>

// ============================================================
// CG1111A A-maze-ing Race - final run
//   Wall following:   CP2 v2 (small pivots away from whichever wall is too close)
//   Colour + actions: CP3
// Layout: ultrasonic sensor on the RIGHT, IR proximity sensor on the LEFT
// ============================================================

// Set to 1 to print sensor readings; set to 0 for real runs (Serial slows the loop)
#define SERIAL_MONITOR_ON 0

// Set to 0 to freeze the motors while calibrating (walls and colour are still read and printed)
#define MOTORS_ON 1

// ---------------- Hardware ----------------
MeDCMotor leftMotor(M1);
MeDCMotor rightMotor(M2);
MeLineFollower lineFinder(PORT_1);
MeBuzzer buzzer;
MeRGBLed led(0, 30);            // the two RGB LEDs on top of the mCore (pin 13)

const int ULTRASONIC_PIN = 10;  // PORT_2 signal pin (S2 = D10)
const int DEC_A = A2;           // PORT_3 S1 -> HD74LS139 pin 2 (1A)
const int DEC_B = A3;           // PORT_3 S2 -> HD74LS139 pin 3 (1B)
const int LDR_PIN = A0;         // PORT_4 S1 -> LDR voltage divider
const int IR_PIN = A1;          // PORT_4 S2 -> IR detector voltage divider

// ---------------- Motion parameters (tune on site) ----------------
int leftSpeed = 245;     // forward speed of left motor
int rightSpeed = 255;    // forward speed of right motor (tune the pair so the car drives straight)
const int SPEED = 150;   // speed used for 90/180 degree turns
int turningTime = 540;   // ms for a 90 degree turn
int doubleRightTurnTime = 580; // ms for each 90 degree turn of a double right (light blue)
int uTurnTime = 1080;    // ms for a 180 degree turn (tuned on its own, not tied to turningTime)
int forwardTime = 780;   // ms to move one grid in double turns
int doubleLeftTime = 830; // ms to move one grid between the two left turns (pink)
int nudgeTime = 1;       // ms of each small steering correction
int delayTime = 10;     // ms pause after each turn

// ---------------- Sensor parameters (tune on site) ----------------
const unsigned long US_TIMEOUT_US = 2000;  // echo timeout, about 34 cm range
const unsigned long US_INTERVAL_MS = 25;   // min gap between pings (avoid stray echoes)
const float SPEED_OF_SOUND_CM_PER_US = 0.0343;
const float US_NO_WALL = 999.0;            // value returned when no echo (missing wall)

float US_TOO_CLOSE = 5.8;   // cm: closer than this -> steer away from right wall
float UTURN_SIDE_CM = 10.5; // cm: right wall closer than this -> car is right of centre, U-turn to the left
float UTURN_RIGHT_MAX_CM = 30.0; // cm: right reading above this (no wall or a bad echo) -> U-turn to the left

float GRID_CM = 27.0;              // cm: from the centre of one grid to the next
float US_CENTRED_CM = 10.5;        // cm: ultrasonic reading when the car is centred in a grid
float FAR_WALL_TOLERANCE_CM = 8.0; // cm: far wall reading further than this from expected is ignored
const unsigned long US_FAR_TIMEOUT_US = 4000;  // echo timeout for the far wall, about 68 cm range

int IR_TOO_CLOSE = 76;     // IR diff above this -> left wall too close (calibrate at 2 cm)
int IR_EMERGENCY = 150;    // IR diff above this -> almost touching the left wall, pivot instead of curving
int irVeerRightSpeed = 120; // right wheel speed while curving away from the left wall (lower = sharper)
const int IR_SETTLE_US = 1500;  // wait for the IR detector voltage to settle after switching
const int IR_SAMPLES = 3;       // number of IR readings averaged per loop

const int COLOUR_SETTLE_MS = 50;  // wait for the LDR to settle after switching colour LED
const int COLOUR_DARK_SETTLE_MS = 100;  // the LDR recovers slowly after a colour LED goes off
const int COLOUR_MAX_ROUNDS = 5;  // give up waiting for two matching rounds after this many
const int RED_ORANGE_VOTE_ROUNDS = 5;  // extra rounds read after a first red or orange; the majority decides (keep it odd)
const int RED_ORANGE_G_SPLIT = 892;    // G ratio below this -> red, otherwise orange (2026-11-11: red 838-872, orange 911-933; re-measure each session)
const int GREEN_BLUE_BR_SPLIT = 575;   // B - R ratio below this -> green, otherwise light blue (measured green 458-487, light blue 663-688)
const int WHITE_SAMPLES = 3;      // rounds averaged for the white baseline at start
const int WHITE_MIN_SIGNAL = 50;  // baseline below this on any channel -> car is not on white

// ---------------- Colour codes ----------------
enum Colour { COLOUR_UNKNOWN, COLOUR_RED, COLOUR_GREEN, COLOUR_ORANGE,
              COLOUR_PINK, COLOUR_LIGHT_BLUE, COLOUR_WHITE };

const char* COLOUR_NAMES[] = { "unknown", "red", "green", "orange",
                               "pink", "light blue", "white" };

// Each paper as a ratio of white {R, G, B}: 1000 = as bright as the white baseline.
// Measured in calibration mode, then rescaled so that white reads exactly 1000.
const int REFERENCE[6][3] = {
  {1000, 1000, 1000},  // white
  { 390,  953,  853},  // green
  { 327,  950,  984},  // light blue
  {1037,  870,  607},  // orange
  {1058,  948,  918},  // pink
  { 999,  775,  597}   // red
};
const int REFERENCE_COLOUR[6] = {
  COLOUR_WHITE, COLOUR_GREEN, COLOUR_LIGHT_BLUE,
  COLOUR_ORANGE, COLOUR_PINK, COLOUR_RED
};

int whiteSignal[3] = {1, 1, 1};  // {R, G, B} measured on white at start, see calibrateWhite()

// ============================================================
// Motion
// ============================================================
void stopMotors() {
  leftMotor.stop();
  rightMotor.stop();
}

// Left motor is mounted mirrored, so negative = forward for it
void moveForward() {
  leftMotor.run(-leftSpeed);
  rightMotor.run(rightSpeed);
}

// Spin right in place for the given time, then stop and pause
void spinRight(int ms) {
  leftMotor.run(-SPEED);
  rightMotor.run(-SPEED);
  delay(ms);
  stopMotors();
  delay(delayTime);
}

void turnRight() {
  spinRight(turningTime);
}

void turnLeft() {
  leftMotor.run(SPEED);
  rightMotor.run(SPEED);
  delay(turningTime);
  stopMotors();
  delay(delayTime);
}

// Spin 180 degrees towards the side with more room. Spin right only when the right wall
// reads as a normal, not-close distance; otherwise (close, missing, or a bad echo) spin left.
void uTurn() {
  float rightCm = readUltrasonicCm();
  if (rightCm < UTURN_SIDE_CM || rightCm > UTURN_RIGHT_MAX_CM) {
    leftMotor.run(SPEED);    // spin left
    rightMotor.run(SPEED);
  } else {
    leftMotor.run(-SPEED);   // spin right
    rightMotor.run(-SPEED);
  }
  delay(uTurnTime);
  stopMotors();
  delay(delayTime);
}

void doubleLeftTurn() {
  turnLeft();
  moveForward();
  delay(doubleLeftTime);
  stopMotors();
  delay(delayTime);
  turnLeft();
}

void doubleRightTurn() {
  int driveTime = doubleRightDriveTime();  // measure before turning, while the far wall is in view
  spinRight(doubleRightTurnTime);
  moveForward();
  delay(driveTime);
  stopMotors();
  delay(delayTime);
  spinRight(doubleRightTurnTime);
}

// Small pivot to the left (away from the right wall)
void nudgeLeft() {
  leftMotor.run(leftSpeed-55);
  rightMotor.run(rightSpeed-55);
  delay(nudgeTime);
}

// Small pivot to the right (away from the left wall)
void nudgeRight() {
  leftMotor.run(-leftSpeed+55);
  rightMotor.run(-rightSpeed+55);
  delay(nudgeTime);
}

// Curve to the right (away from the left wall) while still moving forward
void veerRight() {
  leftMotor.run(-leftSpeed);
  rightMotor.run(irVeerRightSpeed);
}

void celebrate() {
  buzzer.tone(392, 200);
  buzzer.tone(523, 200);
  buzzer.tone(659, 200);
  buzzer.tone(784, 200);
  buzzer.tone(659, 150);
  buzzer.tone(784, 400);
  buzzer.noTone();
}

// ============================================================
// 2-to-4 decoder: exactly one output is active (LOW) at any time
//   Y0 = IR emitter (via L293D), Y1 = green, Y2 = blue, Y3 = red
// ============================================================
void selectY(int y) {
  digitalWrite(DEC_A, (y & 1) ? HIGH : LOW);
  digitalWrite(DEC_B, (y & 2) ? HIGH : LOW);
}

void shineIR()    { selectY(0); }
void shineGreen() { selectY(1); }
void shineBlue()  { selectY(2); }
void shineRed()   { selectY(3); }
void irOff()      { shineGreen(); }  // there is no "all off" state, so pick a colour LED

// ============================================================
// On-board LEDs
//   Calibration (MOTORS_ON 0): which wall is too close
//     green = IR (left), blue = ultrasonic (right), cyan = both, off = neither
//   Running (MOTORS_ON 1): the colour detected at the last waypoint
// ============================================================
void showStatus(bool irClose, bool usClose) {
  static int lastState = -1;
  int state = (irClose ? 1 : 0) + (usClose ? 2 : 0);
  if (state == lastState) {
    return;  // only refresh when it changes, show() is not free
  }
  lastState = state;
  led.setColor(0, 0, irClose ? 60 : 0, usClose ? 60 : 0);
  led.show();
}

void showDetectedColour(int colour) {
  switch (colour) {
    case COLOUR_RED:        led.setColor(0, 180,   0,   0); break;
    case COLOUR_GREEN:      led.setColor(0,   0, 180,   0); break;
    case COLOUR_ORANGE:     led.setColor(0, 180,  60,   0); break;
    case COLOUR_PINK:       led.setColor(0, 180,  30,  90); break;
    case COLOUR_LIGHT_BLUE: led.setColor(0,  30, 120, 180); break;
    case COLOUR_WHITE:      led.setColor(0, 150, 150, 150); break;
    default:                led.setColor(0,   0,   0,   0); break;
  }
  led.show();
}

// ============================================================
// Sensors
// ============================================================

// One ultrasonic measurement in cm, or US_NO_WALL if there is no echo within the timeout.
float pingUltrasonicCm(unsigned long timeoutUs) {
  pinMode(ULTRASONIC_PIN, OUTPUT);
  digitalWrite(ULTRASONIC_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRASONIC_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRASONIC_PIN, LOW);
  pinMode(ULTRASONIC_PIN, INPUT);

  unsigned long duration = pulseIn(ULTRASONIC_PIN, HIGH, timeoutUs);
  if (duration == 0) {
    return US_NO_WALL;  // timed out: no wall within range
  }
  return duration * SPEED_OF_SOUND_CM_PER_US / 2.0;
}

// Returns the distance to the right wall in cm, or US_NO_WALL if there is no echo.
// Pings at most once every US_INTERVAL_MS and reuses the last reading in between.
float readUltrasonicCm() {
  static unsigned long lastPing = 0;
  static float lastCm = US_NO_WALL;
  if (millis() - lastPing < US_INTERVAL_MS) {
    return lastCm;
  }
  lastPing = millis();
  lastCm = pingUltrasonicCm(US_TIMEOUT_US);
  return lastCm;
}

// Median of three readings of the far wall (the right side is open at a double right).
float readFarWallCm() {
  float a = pingUltrasonicCm(US_FAR_TIMEOUT_US);
  delay(US_INTERVAL_MS);
  float b = pingUltrasonicCm(US_FAR_TIMEOUT_US);
  delay(US_INTERVAL_MS);
  float c = pingUltrasonicCm(US_FAR_TIMEOUT_US);
  return max(min(a, b), min(max(a, b), c));
}

// How long to drive so the car stops centred in the next grid: the far wall should end up
// US_CENTRED_CM away. Uses the fixed time if the far wall reading is not believable.
int doubleRightDriveTime() {
  float farCm = readFarWallCm();
  int driveTime = forwardTime - 100;
  if (fabs(farCm - (GRID_CM + US_CENTRED_CM)) <= FAR_WALL_TOLERANCE_CM) {
    driveTime = forwardTime * (farCm - US_CENTRED_CM) / GRID_CM;
  }

  if (SERIAL_MONITOR_ON) {
    Serial.print("far=");
    Serial.print(farCm);
    Serial.print(" driveTime=");
    Serial.println(driveTime);
  }
  return driveTime-20;
}

// Ambient-compensated IR reading: (emitter off) - (emitter on).
// Larger value = more reflected IR = left wall is closer.
int readIR() {
  long total = 0;
  for (int i = 0; i < IR_SAMPLES; i++) {
    irOff();
    delayMicroseconds(IR_SETTLE_US);
    int ambient = analogRead(IR_PIN);
    shineIR();
    delayMicroseconds(IR_SETTLE_US);
    int withIR = analogRead(IR_PIN);
    total += ambient - withIR;
  }
  irOff();
  return total / IR_SAMPLES;
}

// Light seen from each colour LED alone: reading with the LED minus the ambient light.
// Selecting Y0 turns all colour LEDs off (the IR emitter it lights faces the side wall).
// Returns the ambient reading.
int readColourSignals(int signal[3]) {
  shineIR();
  delay(COLOUR_DARK_SETTLE_MS);
  int ambient = analogRead(LDR_PIN);

  shineRed();
  delay(COLOUR_SETTLE_MS);
  signal[0] = analogRead(LDR_PIN) - ambient;

  shineGreen();
  delay(COLOUR_SETTLE_MS);
  signal[1] = analogRead(LDR_PIN) - ambient;

  shineBlue();
  delay(COLOUR_SETTLE_MS);
  signal[2] = analogRead(LDR_PIN) - ambient;

  irOff();
  return ambient;
}

// Measure the white baseline. The car must be sitting on white;
// if it is not, warn (red LEDs + beep) and keep retrying until it is.
void calibrateWhite() {
  while (true) {
    long total[3] = {0, 0, 0};
    int signal[3];
    int ambient = 0;
    for (int i = 0; i < WHITE_SAMPLES; i++) {
      ambient = readColourSignals(signal);
      for (int c = 0; c < 3; c++) {
        total[c] += signal[c];
      }
    }

    bool onWhite = true;
    for (int c = 0; c < 3; c++) {
      whiteSignal[c] = total[c] / WHITE_SAMPLES;
      if (whiteSignal[c] < WHITE_MIN_SIGNAL) {
        onWhite = false;
      }
    }

    if (SERIAL_MONITOR_ON) {
      Serial.print("WHITE ambient=");
      Serial.print(ambient);
      Serial.print(" R=");
      Serial.print(whiteSignal[0]);
      Serial.print(" G=");
      Serial.print(whiteSignal[1]);
      Serial.print(" B=");
      Serial.print(whiteSignal[2]);
      Serial.println(onWhite ? "  ok" : "  NOT ON WHITE");
    }

    if (onWhite) {
      led.setColor(0, 0, 0, 0);
      led.show();
      buzzer.tone(784, 100);
      buzzer.noTone();
      return;
    }

    led.setColor(0, 180, 0, 0);
    led.show();
    buzzer.tone(220, 300);
    buzzer.noTone();
    delay(700);
  }
}

// Read the colour as ratios of the white baseline
// and return the reference colour that is closest (smallest squared distance).
int readColourOnce() {
  int signal[3];
  int ambient = readColourSignals(signal);

  int r = (long)signal[0] * 1000 / whiteSignal[0];
  int g = (long)signal[1] * 1000 / whiteSignal[1];
  int b = (long)signal[2] * 1000 / whiteSignal[2];

  long smallestDifference = 2147483647L;
  int closest = 0;

  for (int i = 0; i < 6; i++) {
    long dr = (long)r - REFERENCE[i][0];
    long dg = (long)g - REFERENCE[i][1];
    long db = (long)b - REFERENCE[i][2];
    long difference = dr * dr + dg * dg + db * db;

    if (difference < smallestDifference) {
      smallestDifference = difference;
      closest = i;
    }
  }

  // Red and orange only differ reliably in G, so let G alone decide between them
  int colour = REFERENCE_COLOUR[closest];
  if (colour == COLOUR_RED || colour == COLOUR_ORANGE) {
    colour = (g < RED_ORANGE_G_SPLIT) ? COLOUR_RED : COLOUR_ORANGE;
  }
  // Green and light blue have the same G; B - R keeps them furthest apart
  if (colour == COLOUR_GREEN || colour == COLOUR_LIGHT_BLUE) {
    colour = (b - r < GREEN_BLUE_BR_SPLIT) ? COLOUR_GREEN : COLOUR_LIGHT_BLUE;
  }

  if (SERIAL_MONITOR_ON) {
    Serial.print("ambient=");
    Serial.print(ambient);
    Serial.print(" signal=");
    Serial.print(signal[0]);
    Serial.print(",");
    Serial.print(signal[1]);
    Serial.print(",");
    Serial.print(signal[2]);
    Serial.print(" ratio R=");
    Serial.print(r);
    Serial.print(" G=");
    Serial.print(g);
    Serial.print(" B=");
    Serial.print(b);
    Serial.print("  colour=");
    Serial.println(COLOUR_NAMES[colour]);
  }

  return colour;
}

// The first round read red or orange: read RED_ORANGE_VOTE_ROUNDS more rounds and let the
// majority decide. The first round is left out of the vote because it reads slightly differently;
// it only breaks a tie.
int voteRedOrange(int firstColour) {
  int reds = 0;
  int oranges = 0;
  for (int i = 0; i < RED_ORANGE_VOTE_ROUNDS; i++) {
    delay(COLOUR_SETTLE_MS);
    int colour = readColourOnce();
    if (colour == COLOUR_RED) {
      reds++;
    } else if (colour == COLOUR_ORANGE) {
      oranges++;
    }
  }
  if (reds == oranges) {
    return firstColour;
  }
  return (reds > oranges) ? COLOUR_RED : COLOUR_ORANGE;
}

// Red and orange go through voteRedOrange().
// Other colours return once two rounds in a row agree,
// or use the last round after COLOUR_MAX_ROUNDS.
int detectColour() {
  int previousColour = COLOUR_UNKNOWN;  // readColourOnce never returns this
  int currentColour = COLOUR_UNKNOWN;

  for (int i = 0; i < COLOUR_MAX_ROUNDS; i++) {
    currentColour = readColourOnce();
    if (currentColour == COLOUR_RED || currentColour == COLOUR_ORANGE) {
      return voteRedOrange(currentColour);
    }
    if (currentColour == previousColour) {
      return currentColour;
    }
    previousColour = currentColour;
    delay(COLOUR_SETTLE_MS);
  }
  return currentColour;
}

// ============================================================
// Waypoint handling
// ============================================================
void handleWaypoint(int colour) {
  stopMotors();
  delay(200);

  switch (colour) {
    case COLOUR_RED:        turnLeft();        break;
    case COLOUR_GREEN:      turnRight();       break;
    case COLOUR_ORANGE:     uTurn();           break;
    case COLOUR_PINK:       doubleLeftTurn();  break;
    case COLOUR_LIGHT_BLUE: doubleRightTurn(); break;
    case COLOUR_WHITE:
      // End of maze: stop for good and play the tune
      stopMotors();
      celebrate();
      while (true) {}
    default:
      // detectColour always returns its closest match, so this is only a safety net
      uTurn();
      break;
  }
}

// ============================================================
// Main program
// ============================================================
void setup() {
  pinMode(DEC_A, OUTPUT);
  pinMode(DEC_B, OUTPUT);
  irOff();
  led.setpin(13);
  led.setColor(0, 0, 0, 0);
  led.show();
  if (SERIAL_MONITOR_ON) {
    Serial.begin(9600);
  }
  delay(1500);
  calibrateWhite();  // place the car on white before switching on
}

void loop() {
  // 1. Black strip has the highest priority: stop, read the colour, act on it
  if (MOTORS_ON && lineFinder.readSensors() == S1_IN_S2_IN) {
    stopMotors();
    int colour = detectColour();
    showDetectedColour(colour);
    handleWaypoint(colour);
    return;
  }

  // 2. Read both side sensors
  float rightCm = readUltrasonicCm();
  int leftIR = readIR();

  if (SERIAL_MONITOR_ON) {
    Serial.print("US:");
    Serial.print(rightCm);
    Serial.print(",IR:");
    Serial.println(leftIR);
  }

  if (!MOTORS_ON) {
    // Calibration mode: never drive. LEDs show which wall is too close,
    // and the colour under the car is printed (with SERIAL_MONITOR_ON 1).
    stopMotors();
    showStatus(leftIR > IR_TOO_CLOSE, rightCm < US_TOO_CLOSE);
    doubleRightDriveTime();  // only for its printout: check the far wall reading
    int colour = detectColour();
    if (SERIAL_MONITOR_ON) {
      Serial.print("final=");
      Serial.println(COLOUR_NAMES[colour]);
    }
    return;
  }

  // 3. Decide one action per loop
  if (rightCm < US_TOO_CLOSE) {
    nudgeLeft();                 // too close to the right wall
  } else if (leftIR > IR_EMERGENCY) {
    nudgeRight();                // almost touching the left wall: pivot away
  } else if (leftIR > IR_TOO_CLOSE) {
    veerRight();                 // too close to the left wall: curve away while moving
  } else {
    moveForward();               // no wall too close on either side
  }
}
