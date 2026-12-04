#include <MeMCore.h>

// ============================================================
// CG1111A A-maze-ing Race - movement + wall following (CP2)
// Layout: ultrasonic sensor on the RIGHT, IR proximity sensor on the LEFT
// ============================================================

// Set to 1 to print sensor readings; set to 0 for real runs (Serial slows the loop)

#define SERIAL_MONITOR_ON 0
// // Set to 0 to freeze the motors while calibrating (sensors are still read and printed)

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
int rightSpeed = 255;    // forward speed of right motor (lower to cancel drift)
const int SPEED = 150;   // speed used for 90/180 degree turns
int turningTime = 560;   // ms for a 90 degree turn
int forwardTime = 850;   // ms to move one grid in double turns
int nudgeTime = 2;      // ms of each small steering correction
int delayTime = 500;     // ms pause after each turn

// ---------------- Sensor parameters (tune on site) ----------------
const unsigned long US_TIMEOUT_US = 2000;  // echo timeout, about 34 cm range
const unsigned long US_INTERVAL_MS = 25;   // min gap between pings (avoid stray echoes)
const float SPEED_OF_SOUND_CM_PER_US = 0.0343;
const float US_NO_WALL = 999.0;            // value returned when no echo (missing wall)

float US_TOO_CLOSE = 5.5;   // cm: closer than this -> steer away from right wall

int IR_TOO_CLOSE = 100;     // IR diff above this -> left wall too close (calibrate at 2 cm)
const int IR_SETTLE_US = 1500;  // wait for the IR detector voltage to settle after switching
const int IR_SAMPLES = 2;       // number of IR readings averaged per loop

// ---------------- Colour codes ----------------
enum Colour { COLOUR_UNKNOWN, COLOUR_RED, COLOUR_GREEN, COLOUR_ORANGE,
              COLOUR_PINK, COLOUR_LIGHT_BLUE, COLOUR_WHITE };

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

void turnRight() {
  leftMotor.run(-SPEED);
  rightMotor.run(-SPEED);
  delay(turningTime);
  stopMotors();
  delay(delayTime);
}

void turnLeft() {
  leftMotor.run(SPEED);
  rightMotor.run(SPEED);
  delay(turningTime);
  stopMotors();
  delay(delayTime);
}

void uTurn() {
  float rightCm = readUltrasonicCm();
  if (rightCm<8){
    leftMotor.run(SPEED);
    rightMotor.run(SPEED);
    delay(2 * turningTime);
    stopMotors();
    delay(delayTime);
  }else{
    leftMotor.run(-SPEED);
    rightMotor.run(-SPEED);
    delay(2 * turningTime);
    stopMotors();
    delay(delayTime);
  }
  
}

void doubleLeftTurn() {
  turnLeft();
  moveForward();
  delay(forwardTime);
  stopMotors();
  delay(delayTime);
  turnLeft();
}

void doubleRightTurn() {
  turnRight();
  moveForward();
  delay(forwardTime);
  stopMotors();
  delay(delayTime);
  turnRight();
}

// Small pivot to the left (away from the right wall)
void nudgeLeft() {
  leftMotor.run(leftSpeed);
  rightMotor.run(rightSpeed);
  delay(nudgeTime);
}

// Small pivot to the right (away from the left wall)
void nudgeRight() {
  leftMotor.run(-leftSpeed);
  rightMotor.run(-rightSpeed);
  delay(nudgeTime);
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
// On-board status LEDs
//   green = IR sees the left wall too close
//   blue  = ultrasonic sees the right wall too close
//   cyan  = both, off = neither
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

// ============================================================
// Sensors
// ============================================================

// Returns the distance to the right wall in cm, or US_NO_WALL if there is no echo.
// Pings at most once every US_INTERVAL_MS and reuses the last reading in between.
float readUltrasonicCm() {
  static unsigned long lastPing = 0;
  static float lastCm = US_NO_WALL;
  if (millis() - lastPing < US_INTERVAL_MS) {
    return lastCm;
  }
  lastPing = millis();

  pinMode(ULTRASONIC_PIN, OUTPUT);
  digitalWrite(ULTRASONIC_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRASONIC_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRASONIC_PIN, LOW);
  pinMode(ULTRASONIC_PIN, INPUT);

  unsigned long duration = pulseIn(ULTRASONIC_PIN, HIGH, US_TIMEOUT_US);
  if (duration == 0) {
    lastCm = US_NO_WALL;  // timed out: no wall within range
  } else {
    lastCm = duration * SPEED_OF_SOUND_CM_PER_US / 2.0;
  }
  return lastCm;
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

// Colour sensing is CP3 work: always reports unknown for now
int detectColour() {
  shineRed();
  delay(50);
  int r = analogRead(LDR_PIN);

  shineGreen();
  delay(50);
  int g = analogRead(LDR_PIN);

  shineBlue();
  delay(50);
  int b = analogRead(LDR_PIN);

  irOff();

  const int reference[6][3] = {
    {543, 907, 738},  //white
    {298, 792, 610},  //green
    {250, 777, 687},  //blue
    {541, 717, 422},  //orange
    {535, 798, 652},  //pink
    {511, 640, 405}   //red
  };

  const int colourCode[6] = {
    COLOUR_WHITE, COLOUR_GREEN, COLOUR_LIGHT_BLUE,
    COLOUR_ORANGE, COLOUR_PINK, COLOUR_RED
  };

  long smallestDifference = 2147483647L;
  int closest = 0;

  for (int i = 0; i < 6; i++) {
    long dr = (long)r - reference[i][0];
    long dg = (long)g - reference[i][1];
    long db = (long)b - reference[i][2];
    long difference = dr * dr + dg * dg + db * db;

    if (difference < smallestDifference) {
      smallestDifference = difference;
      closest = i;
    }
  }

  if (SERIAL_MONITOR_ON) {
    Serial.print("R=");
    Serial.print(r);
    Serial.print(" G=");
    Serial.print(g);
    Serial.print(" B=");
    Serial.print(b);
    Serial.print("  colour code=");
    Serial.println(colourCode[closest]);
  }

  return colourCode[closest];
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
      // Placeholder until the colour sensor works: behave like CP1 and U-turn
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
  delay(3000);
}

void loop() {
  if (!MOTORS_ON) {
    stopMotors();
    return;
  }

  // Check black strip first
  int lineState = lineFinder.readSensors();

  // if (SERIAL_MONITOR_ON) {
  //   Serial.print("Line: ");
  //   Serial.println(lineState);
  // }

  if (lineState == S1_IN_S2_IN) {
    // Only detect colour when black strip is detected
    stopMotors();
    int colour = detectColour();
    showDetectedColour(colour);
    handleWaypoint(colour);
    return;
  }

  // Normal wall following
  float rightCm = readUltrasonicCm();
  int leftIR = readIR();

  // if (SERIAL_MONITOR_ON) {
  //   Serial.print("US: ");
  //   Serial.print(rightCm);
  //   Serial.print(", IR: ");
  //   Serial.println(leftIR);
  // }

  if (rightCm < US_TOO_CLOSE) {
    nudgeLeft();
  } else if (leftIR > IR_TOO_CLOSE) {
    nudgeRight();
  } else {
    moveForward();
  }
}
// void loop() {
//   stopMotors();

//   shineRed();
//   delay(50);
//   int r = analogRead(LDR_PIN);

//   shineGreen();
//   delay(50);
//   int g = analogRead(LDR_PIN);

//   shineBlue();
//   delay(50);
//   int b = analogRead(LDR_PIN);

//   irOff();

//   Serial.print("R=");
//   Serial.print(r);
//   Serial.print(" G=");
//   Serial.print(g);
//   Serial.print(" B=");
//   Serial.println(b);

//   delay(300);
// }