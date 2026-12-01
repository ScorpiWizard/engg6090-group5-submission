// encoder_check.ino  -  ENGG*6090 Lab 2, bench check (not in the manual)
// Task: find the REAL encoder counts per output-shaft revolution, and check
//       that channel B works (it gives the direction).
//       Why: the motor manual is ambiguous (3 or 7 pulses per rear-shaft rev).
// Board:   Arduino Mega 2560 or Uno
// Verified: compiles with arduino-cli 1.4.1, arduino:avr 1.8.7 (mega and uno).
//
// Wiring: same as task2_speed_control. The HC-SR04 can stay connected.
//   Encoder CH.A (blue) -> D2, CH.B (purple) -> D3, VCC (brown) -> 5V, GND (green) -> GND.
//   L293D as in Task 2 (only needed for method B).
//
// Method A, by hand (best, no power supply needed):
//   1. Put a tape flag on the OUTPUT shaft. Type z + Enter to zero.
//   2. Turn the output shaft slowly, exactly 5 full turns, one way.
//   3. Counts per output rev = rise_a / 5. Expect 140 if the motor manual is right
//      (7 pulses x 20:1). rev_est shows rise_a / 140, so it should read 5.00.
//   4. Turn back 5 turns. quad must go back to about 0.
//      quad goes up one way and down the other -> channel B works.
//      quad only ever goes up (or stays 0) -> check the purple wire on D3.
//
// Method B, motor on (checks it under power):
//   1. 12 V on, as in Task 2. Type m60 + Enter: the motor runs at PWM 60 for 10 s.
//      (m-60 runs it backwards. x stops it at once.)
//   2. Film the tape flag with your phone (slow motion helps). Count the turns.
//   3. Counts per output rev = rise_a of the run / turns counted. The sketch
//      prints the run total at the end.
//
// Serial: 115200 baud. CSV: # comments, one header line, then numbers:
//   t_ms,pwm,rise_a,rise_b,quad,rev_est
//   rise_a / rise_b = rising edges on A / B since the last z (should be about equal)
//   quad  = full quadrature count, 4 per A pulse, + when A leads B (manual Fig. 2.18)
//   rev_est = rise_a / COUNTS_PER_OUT_REV (output-shaft turns, if 140 is right)
// A row prints when a count changes (max 5 per second), else every 2 s.

const int PIN_EN    = 9;    // L293D pin 1, Enable 1,2 (PWM)
const int PIN_IN1   = 8;    // L293D pin 2, Input 1
const int PIN_IN2   = 7;    // L293D pin 7, Input 2
const int PIN_ENC_A = 2;    // interrupt pin on Mega and Uno
const int PIN_ENC_B = 3;    // interrupt pin on Mega and Uno

// Expected value to compare against. See task2_speed_control for the PPR ambiguity.
const float ENC_PPR_MOTOR = 7.0;     // motor manual PDF p.3 (the "3 pulses" is struck through)
const float GEAR_RATIO    = 20.0;    // lab manual
const float COUNTS_PER_OUT_REV = ENC_PPR_MOTOR * GEAR_RATIO;   // 140

const unsigned long RUN_MS = 10000;  // method B run time
const unsigned long MIN_PRINT_MS = 200;
const unsigned long HEARTBEAT_MS = 2000;

volatile unsigned long riseA = 0;
volatile unsigned long riseB = 0;
volatile long quad = 0;
volatile uint8_t lastAB = 0;

// Quadrature decode table. Index = (old AB state << 2) | new AB state.
// A leads B: 00 -> 10 -> 11 -> 01 -> 00 gives +1 per step. The reverse gives -1.
// 0 = no change, or an impossible jump (both bits flipped: a missed edge).
const int8_t QUAD_TABLE[16] = { 0, -1, +1,  0,
                               +1,  0,  0, -1,
                               -1,  0,  0, +1,
                                0, +1, -1,  0 };

// Runs on every change (rising or falling) of A or B.
void onEdge() {
  uint8_t a = digitalRead(PIN_ENC_A);
  uint8_t b = digitalRead(PIN_ENC_B);
  uint8_t ab = (a << 1) | b;
  quad += QUAD_TABLE[(lastAB << 2) | ab];
  if (a && !(lastAB & 2)) riseA++;     // A went 0 -> 1
  if (b && !(lastAB & 1)) riseB++;     // B went 0 -> 1
  lastAB = ab;
}

int pwmNow = 0;                        // signed: + forward, - reverse
bool running = false;
unsigned long runStartMs = 0;
unsigned long runStartRise = 0;
unsigned long lastPrintMs = 0;
unsigned long lastRiseA = 0, lastRiseB = 0;
long lastQuad = 0;

char cmd[16];
int cmdLen = 0;
unsigned long lastCharMs = 0;

void setMotor(int pwm) {
  pwmNow = pwm;
  if (pwm >= 0) { digitalWrite(PIN_IN1, HIGH); digitalWrite(PIN_IN2, LOW); }   // forward
  else          { digitalWrite(PIN_IN1, LOW);  digitalWrite(PIN_IN2, HIGH); }  // reverse
  analogWrite(PIN_EN, constrain(abs(pwm), 0, 255));
}

void snapshot(unsigned long &ra, unsigned long &rb, long &q) {
  noInterrupts();
  ra = riseA; rb = riseB; q = quad;
  interrupts();
}

void zeroCounts() {
  noInterrupts();
  riseA = 0; riseB = 0; quad = 0;
  interrupts();
  Serial.println("# counts zeroed");
}

void stopRun(const char* why) {
  unsigned long ra, rb; long q;
  snapshot(ra, rb, q);
  float s = (millis() - runStartMs) / 1000.0;
  unsigned long n = ra - runStartRise;
  setMotor(0);
  running = false;
  Serial.print("# run ");        Serial.print(why);
  Serial.print(": rise_a=");     Serial.print(n);
  Serial.print(" in ");          Serial.print(s, 2);
  Serial.print(" s = ");         Serial.print(n / s, 1);
  Serial.print(" edges/s. If COUNTS_PER_OUT_REV=");  Serial.print(COUNTS_PER_OUT_REV, 0);
  Serial.print(" that is ");     Serial.print(60.0 * n / (COUNTS_PER_OUT_REV * s), 1);
  Serial.println(" rpm. Counts per rev = rise_a / turns you counted.");
}

void runCommand() {
  if (cmdLen == 0) return;
  cmd[cmdLen] = '\0';
  cmdLen = 0;
  char c = tolower(cmd[0]);
  if (c == 'z') { zeroCounts(); return; }
  if (c == 'x') { if (running) stopRun("stopped"); else setMotor(0); return; }
  if (c == 'm') {
    int pwm = constrain(atoi(cmd + 1), -255, 255);
    unsigned long ra, rb; long q;
    snapshot(ra, rb, q);
    runStartRise = ra;
    runStartMs = millis();
    running = true;
    setMotor(pwm);
    Serial.print("# run start: pwm=");  Serial.print(pwm);
    Serial.print(" for ");              Serial.print(RUN_MS / 1000);
    Serial.println(" s. Count the output-shaft turns.");
    return;
  }
  Serial.print("# unknown command: ");
  Serial.println(cmd);
}

void handleSerial() {
  while (Serial.available() > 0) {
    char ch = Serial.read();
    lastCharMs = millis();
    if (ch == '\n' || ch == '\r') { runCommand(); continue; }
    if (cmdLen < 15) cmd[cmdLen++] = ch;
  }
  if (cmdLen > 0 && millis() - lastCharMs > 200) runCommand();
}

void setup() {
  pinMode(PIN_EN, OUTPUT);
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  setMotor(0);
  pinMode(PIN_ENC_A, INPUT_PULLUP);    // open-drain outputs need a pull-up (motor manual p.8)
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  lastAB = (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), onEdge, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), onEdge, CHANGE);

  Serial.begin(115200);
  Serial.println("# ENGG*6090 Lab 2 encoder check. A=D2, B=D3.");
  Serial.println("# z = zero, m<pwm> = run 10 s (m-60 = reverse), x = stop.");
  Serial.print("# expected COUNTS_PER_OUT_REV = ");
  Serial.println(COUNTS_PER_OUT_REV, 0);
  Serial.println("t_ms,pwm,rise_a,rise_b,quad,rev_est");
}

void loop() {
  handleSerial();
  if (running && millis() - runStartMs >= RUN_MS) stopRun("done");

  unsigned long now = millis();
  if (now - lastPrintMs < MIN_PRINT_MS) return;

  unsigned long ra, rb; long q;
  snapshot(ra, rb, q);
  bool changed = (ra != lastRiseA) || (rb != lastRiseB) || (q != lastQuad);
  if (!changed && now - lastPrintMs < HEARTBEAT_MS) return;

  lastPrintMs = now;
  lastRiseA = ra; lastRiseB = rb; lastQuad = q;
  Serial.print(now);        Serial.print(',');
  Serial.print(pwmNow);     Serial.print(',');
  Serial.print(ra);         Serial.print(',');
  Serial.print(rb);         Serial.print(',');
  Serial.print(q);          Serial.print(',');
  Serial.println(ra / COUNTS_PER_OUT_REV, 3);
}
