// Bring-up test for the IR proximity sensor and colour sensor.
// Wiring check only, not the final project code.
//
// A2 -> 74LS139 1A, A3 -> 74LS139 1B   (Port 3)
// A0 <- LDR divider, A1 <- IR detector (Port 4)
//
// Serial Monitor at 9600 baud. Send a character:
//   'i' / 'g' / 'b' / 'r' : hold that decoder state (check with multimeter / phone camera)
//   'm'                   : stream readings (default)
//   'w' then 'k'          : capture white, then black paper; prints R/G/B difference (want > 200)

#define SEL_A A2
#define SEL_B A3
#define LDR_PIN A0
#define IR_PIN A1

#define LED_SETTLE_MS 150   // LDR settling time; shorten once you know what is enough
#define IR_SETTLE_US 1000   // brief Fig. 15: detector needs ~1 ms after emitter turns on
#define SAMPLES 5

enum DecoderState { IR_ON, GREEN, BLUE, RED };
const DecoderState IDLE_STATE = GREEN;  // never idle on IR_ON: emitter would sit at its power limit

void setState(DecoderState s) {
  // Y0 = A0B0, Y1 = A1B0, Y2 = A0B1, Y3 = A1B1
  digitalWrite(SEL_A, (s == GREEN || s == RED) ? HIGH : LOW);
  digitalWrite(SEL_B, (s == BLUE || s == RED) ? HIGH : LOW);
}

int avgRead(int pin) {
  long total = 0;
  for (int i = 0; i < SAMPLES; i++) total += analogRead(pin);
  return total / SAMPLES;
}

void readIR(int &baseline, int &lit) {
  setState(IDLE_STATE);
  delayMicroseconds(IR_SETTLE_US);
  baseline = avgRead(IR_PIN);
  setState(IR_ON);
  delayMicroseconds(IR_SETTLE_US);
  lit = avgRead(IR_PIN);
  setState(IDLE_STATE);
}

int readLDR(DecoderState led) {
  setState(led);
  delay(LED_SETTLE_MS);
  analogRead(LDR_PIN);  // discard first conversion
  int v = avgRead(LDR_PIN);
  setState(IDLE_STATE);
  return v;
}

char mode = 'm';
int whiteRGB[3] = {-1, -1, -1};

void readRGB(int rgb[3]) {
  rgb[0] = readLDR(RED);
  rgb[1] = readLDR(GREEN);
  rgb[2] = readLDR(BLUE);
}

void printRGB(const char *label, const int rgb[3]) {
  Serial.print(label);
  Serial.print(" R="); Serial.print(rgb[0]);
  Serial.print(" G="); Serial.print(rgb[1]);
  Serial.print(" B="); Serial.println(rgb[2]);
}

void captureWhite() {
  readRGB(whiteRGB);
  printRGB("WHITE", whiteRGB);
  Serial.println("Now put BLACK paper under the sensor and send 'k'");
}

void captureBlack() {
  if (whiteRGB[0] < 0) {
    Serial.println("Send 'w' with WHITE paper first");
    return;
  }
  int blackRGB[3];
  readRGB(blackRGB);
  printRGB("BLACK", blackRGB);
  const char *names[3] = {"R", "G", "B"};
  for (int c = 0; c < 3; c++) {
    int diff = whiteRGB[c] - blackRGB[c];
    Serial.print(names[c]); Serial.print(" diff="); Serial.print(diff);
    Serial.println(diff > 200 ? "  OK" : "  TOO SMALL (LED too bright? raise its resistor)");
  }
}

void setup() {
  Serial.begin(9600);
  pinMode(SEL_A, OUTPUT);
  pinMode(SEL_B, OUTPUT);
  setState(IDLE_STATE);
  Serial.println("i/g/b/r = hold state, m = stream readings, w/k = white/black check");
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'i' || c == 'g' || c == 'b' || c == 'r' || c == 'm') mode = c;
    if (c == 'w') { mode = 'x'; captureWhite(); }
    if (c == 'k') { mode = 'x'; captureBlack(); }
  }

  if (mode == 'x') { setState(IDLE_STATE); return; }  // paused after a w/k capture; send 'm' to resume

  if (mode == 'i') { setState(IR_ON); return; }
  if (mode == 'g') { setState(GREEN); return; }
  if (mode == 'b') { setState(BLUE); return; }
  if (mode == 'r') { setState(RED); return; }

  int baseline, lit;
  readIR(baseline, lit);
  int r = readLDR(RED);
  int g = readLDR(GREEN);
  int b = readLDR(BLUE);

  Serial.print("IR base="); Serial.print(baseline);
  Serial.print(" lit=");    Serial.print(lit);
  Serial.print(" delta=");  Serial.print(baseline - lit);
  Serial.print(" | LDR R="); Serial.print(r);
  Serial.print(" G=");       Serial.print(g);
  Serial.print(" B=");       Serial.println(b);
  delay(200);
}
