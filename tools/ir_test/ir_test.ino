// IR sensor bench test (motors are never driven)
// MODE 0: cycle Y0..Y3 once per second (check the colour LEDs)
// MODE 1: print ambient / with-IR / diff for the Serial Plotter
// MODE 2: hold IR emitter ON  (Y0 selected) - for multimeter checks
// MODE 3: hold IR emitter OFF (Y1 selected) - for multimeter checks
const int MODE = 3;

const int DEC_A = A2;   // PORT_3 S1 -> HD74LS139 pin 2 (1A)
const int DEC_B = A3;   // PORT_3 S2 -> HD74LS139 pin 3 (1B)
const int IR_PIN = A1;  // PORT_4 S2 -> IR detector voltage divider

// Select one of Y0..Y3 (active LOW, exactly one is active at a time)
void selectY(int y) {
  digitalWrite(DEC_A, (y & 1) ? HIGH : LOW);
  digitalWrite(DEC_B, (y & 2) ? HIGH : LOW);
}

void irOn()  { selectY(0); }  // Y0 -> L293D -> IR emitter on
void irOff() { selectY(1); }  // Y1 (green LED) -> IR emitter off

// Returns (emitter off) - (emitter on): larger = more reflected IR
int readIR(int &offVal, int &onVal) {
  irOff();
  delay(2);
  offVal = analogRead(IR_PIN);
  irOn();
  delay(2);
  onVal = analogRead(IR_PIN);
  irOff();
  return offVal - onVal;
}

void setup() {
  Serial.begin(9600);
  pinMode(DEC_A, OUTPUT);
  pinMode(DEC_B, OUTPUT);
  irOff();
}

void loop() {
  if (MODE == 0) {
    for (int y = 0; y < 4; y++) {
      selectY(y);
      Serial.print("Y");
      Serial.println(y);
      delay(1000);
    }
  } else if (MODE == 1) {
    int offVal, onVal;
    int diff = readIR(offVal, onVal);
    Serial.print("off:");
    Serial.print(offVal);
    Serial.print(",on:");
    Serial.print(onVal);
    Serial.print(",diff:");
    Serial.println(diff);
    delay(100);
  } else {
    // MODE 2 / 3: hold one state so it can be probed with a multimeter
    if (MODE == 2) {
      irOn();
    } else {
      irOff();
    }
    Serial.print("A1 raw:");
    Serial.println(analogRead(IR_PIN));
    delay(200);
  }
}
