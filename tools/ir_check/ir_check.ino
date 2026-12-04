// IR sensor check after replacing the L293D (motors are never driven)
// Type one letter in the Serial Monitor (9600 baud) and press Enter:
//   m = measure: print ambient / with-IR / diff continuously (default)
//   o = hold IR emitter ON  (for multimeter: L293D pin 6 should be ~1 V)
//   f = hold IR emitter OFF (for multimeter: L293D pin 6 should be > 3.5 V)

const int DEC_A = A2;   // PORT_3 S1 -> HD74LS139 pin 2 (1A)
const int DEC_B = A3;   // PORT_3 S2 -> HD74LS139 pin 3 (1B)
const int IR_PIN = A1;  // PORT_4 S2 -> IR detector voltage divider

const int SETTLE_MS = 2;   // wait for the detector voltage to settle after switching
const int SAMPLES = 4;     // readings averaged per printed line

char mode = 'm';

// Select one of Y0..Y3 (active LOW, exactly one is active at a time)
void selectY(int y) {
  digitalWrite(DEC_A, (y & 1) ? HIGH : LOW);
  digitalWrite(DEC_B, (y & 2) ? HIGH : LOW);
}

void irOn()  { selectY(0); }  // Y0 -> L293D -> IR emitter on
void irOff() { selectY(1); }  // Y1 (green LED) -> IR emitter off

void setup() {
  Serial.begin(9600);
  pinMode(DEC_A, OUTPUT);
  pinMode(DEC_B, OUTPUT);
  irOff();
  Serial.println("IR check: m = measure, o = IR on, f = IR off");
}

void loop() {
  // Switch mode when a letter arrives from the Serial Monitor
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 'm' || c == 'o' || c == 'f') {
      mode = c;
    }
  }

  if (mode == 'o') {
    irOn();
    Serial.print("IR ON  hold, A1 raw: ");
    Serial.println(analogRead(IR_PIN));
    delay(300);
  } else if (mode == 'f') {
    irOff();
    Serial.print("IR OFF hold, A1 raw: ");
    Serial.println(analogRead(IR_PIN));
    delay(300);
  } else {
    long offSum = 0;
    long onSum = 0;
    for (int i = 0; i < SAMPLES; i++) {
      irOff();
      delay(SETTLE_MS);
      offSum += analogRead(IR_PIN);   // ambient only
      irOn();
      delay(SETTLE_MS);
      onSum += analogRead(IR_PIN);    // ambient + reflected IR
    }
    irOff();
    int offVal = offSum / SAMPLES;
    int onVal = onSum / SAMPLES;
    Serial.print("off:");
    Serial.print(offVal);
    Serial.print(",on:");
    Serial.print(onVal);
    Serial.print(",diff:");
    Serial.println(offVal - onVal);
    delay(100);
  }
}
