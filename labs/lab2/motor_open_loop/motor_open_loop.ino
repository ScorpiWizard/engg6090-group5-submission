// motor_open_loop.ino  -  ENGG*6090 Lab 2, motor model test (supports manual s.2.1, eq. 2.1-2.3)
// Task: drive the motor with fixed PWM values (no feedback) and log the speed.
//       Gives (a) steady rpm vs PWM -> plant gain K and dead zone,
//             (b) a step response -> time constant tau for the model G(s) ~ K / (tau*s + 1),
//             (c) the top speed at PWM 255 -> SP_MAX_RPM for Task 2,
//             (d) data for choosing a starting KP / KI.
// Board:   Arduino Mega 2560 or Uno
// Verified: compiles with arduino-cli 1.4.1, arduino:avr 1.8.7 (mega and uno).
//
// Wiring: same as task2_speed_control (L293D + motor + encoder; HC-SR04 not used).
//   12 V MAX on L293D pin 8. Common ground. Motor shaft free (no load), hands clear.
//
// Test plan (about 55 s). It starts by itself 3 s after reset:
//   1. Step:        PWM 0 for 1 s, STEP_PWM for 3 s, 0 for 2 s.
//   2. Sweep up:    PWM 0, 25, 50 ... 250, 255. HOLD_MS each.
//   3. Sweep down:  the same levels back to 0 (shows sticking / hysteresis).
//   Type x + Enter to stop at once. Type g + Enter to run the plan again.
//
// Speed: eq. 2.4 rpm = 60 * n / (PPR * dt), with n = new CH.A edges and dt =
//        exact time between the newest edges (see task2_speed_control).
//
// Serial: 115200 baud (50 rows/s needs it). CSV: # comments, one header line, then numbers:
//   t_ms,pwm,counts,rpm
//   counts = total CH.A rising edges since reset, rpm = output-shaft rpm.

// ---------- Pins (same as Task 2) ----------
const int PIN_EN    = 9;    // L293D pin 1, Enable 1,2 (PWM)
const int PIN_IN1   = 8;    // L293D pin 2, Input 1
const int PIN_IN2   = 7;    // L293D pin 7, Input 2
const int PIN_ENC_A = 2;    // encoder CH.A (interrupt)
const int PIN_ENC_B = 3;    // encoder CH.B (not needed here)

// ---------- Encoder: CHECK with encoder_check (PPR is ambiguous, 3 vs 7) ----------
const float ENC_PPR_MOTOR = 7.0;     // motor manual PDF p.3: "3 pulses" struck through, 7 live
const float GEAR_RATIO    = 20.0;    // lab manual "20:1 ratio"
const float COUNTS_PER_OUT_REV = ENC_PPR_MOTOR * GEAR_RATIO;   // 140

// ---------- Test plan ----------
const int STEP_PWM = 200;
const unsigned long STEP_MS[3] = { 1000, 3000, 2000 };   // before, on, after
const int SWEEP_STEP = 25;
const unsigned long HOLD_MS = 2000;     // long enough to reach steady speed
const unsigned long SAMPLE_MS = 20;     // 50 samples per second
const unsigned long START_DELAY_MS = 3000;
const unsigned long STALE_US = 300000UL;  // last edge older than this -> use the plain sample period
const unsigned long TAIL_MS = 2000;       // keep logging 2 s after the plan ends, then go quiet

volatile unsigned long encCount = 0;
volatile unsigned long encLastUs = 0;

void onEncA() {
  encCount++;
  encLastUs = micros();
}

// Plan state
int planLevels[40];        // PWM for each stage
unsigned long planMs[40];  // how long each stage lasts
int planLen = 0;
int stage = -1;            // -1 = idle
unsigned long stageStartMs = 0;
bool waitingToStart = true;
unsigned long bootMs = 0;
unsigned long stopMs = 0;

unsigned long lastSampleMs = 0;
unsigned long lastSampleUs = 0;
unsigned long prevCount = 0;
unsigned long prevEdgeUs = 0;
float rpm = 0;
int pwmNow = 0;

char cmd[16];
int cmdLen = 0;
unsigned long lastCharMs = 0;

void addStage(int pwm, unsigned long ms) {
  if (planLen < 40) { planLevels[planLen] = pwm; planMs[planLen] = ms; planLen++; }
}

void buildPlan() {
  planLen = 0;
  addStage(0, STEP_MS[0]);
  addStage(STEP_PWM, STEP_MS[1]);
  addStage(0, STEP_MS[2]);
  for (int p = 0; p < 255; p += SWEEP_STEP) addStage(p, HOLD_MS);
  addStage(255, HOLD_MS);
  for (int p = (255 / SWEEP_STEP) * SWEEP_STEP; p >= 0; p -= SWEEP_STEP) addStage(p, HOLD_MS);
}

void setMotor(int pwm) {
  pwmNow = pwm;
  digitalWrite(PIN_IN1, HIGH);        // forward (lab manual)
  digitalWrite(PIN_IN2, LOW);
  analogWrite(PIN_EN, pwm);
}

void startPlan() {
  stage = 0;
  stageStartMs = millis();
  setMotor(planLevels[0]);
  Serial.println("# plan start: step test, then sweep up and down");
}

void stopPlan(const char* why) {
  stage = -1;
  stopMs = millis();
  setMotor(0);
  Serial.print("# plan ");
  Serial.println(why);
}

// eq. 2.4 with edge-to-edge timing (same method as task2_speed_control).
float measureRpm(float loopDtS) {
  noInterrupts();
  unsigned long c = encCount;
  unsigned long tEdge = encLastUs;
  interrupts();
  unsigned long n = c - prevCount;
  if (n > 0) {
    unsigned long dtUs = tEdge - prevEdgeUs;
    prevCount = c;
    prevEdgeUs = tEdge;
    if (dtUs > STALE_US) return 60.0 * n / (COUNTS_PER_OUT_REV * loopDtS);   // after a stop
    return 60.0e6 * n / (COUNTS_PER_OUT_REV * dtUs);
  }
  unsigned long sinceUs = micros() - prevEdgeUs;
  if (sinceUs > 500000UL) return 0;
  float ceiling = 60.0e6 / (COUNTS_PER_OUT_REV * sinceUs);
  return min(rpm, ceiling);
}

void runCommand() {
  if (cmdLen == 0) return;
  cmd[cmdLen] = '\0';
  cmdLen = 0;
  char c = tolower(cmd[0]);
  if (c == 'x') { waitingToStart = false; stopPlan("stopped by x"); }
  else if (c == 'g') { waitingToStart = false; startPlan(); }
  else { Serial.print("# unknown command: "); Serial.println(cmd); }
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
  pinMode(PIN_ENC_A, INPUT_PULLUP);   // open-drain encoder outputs (motor manual p.8)
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), onEncA, RISING);
  buildPlan();

  Serial.begin(115200);
  Serial.println("# ENGG*6090 Lab 2 open-loop motor test (no feedback).");
  Serial.print("# COUNTS_PER_OUT_REV=");  Serial.print(COUNTS_PER_OUT_REV, 1);
  Serial.print(" STEP_PWM=");             Serial.print(STEP_PWM);
  Serial.print(" HOLD_MS=");              Serial.print(HOLD_MS);
  Serial.print(" SAMPLE_MS=");            Serial.println(SAMPLE_MS);
  Serial.println("# Motor starts in 3 s. x = stop, g = run again.");
  Serial.println("t_ms,pwm,counts,rpm");

  bootMs = millis();
  prevEdgeUs = micros();
  lastSampleUs = micros();
  lastSampleMs = millis();
}

void loop() {
  handleSerial();
  unsigned long now = millis();

  if (waitingToStart && now - bootMs >= START_DELAY_MS) {
    waitingToStart = false;
    startPlan();
  }

  if (stage >= 0 && now - stageStartMs >= planMs[stage]) {   // next stage
    stage++;
    if (stage >= planLen) stopPlan("done");
    else { stageStartMs = now; setMotor(planLevels[stage]); }
  }

  if (stage < 0 && !waitingToStart && now - stopMs > TAIL_MS) return;   // idle: stay quiet
  if (now - lastSampleMs < SAMPLE_MS) return;
  lastSampleMs = now;
  unsigned long nowUs = micros();
  float dtS = (nowUs - lastSampleUs) / 1.0e6;
  lastSampleUs = nowUs;
  rpm = measureRpm(dtS);

  noInterrupts();
  unsigned long c = encCount;
  interrupts();

  Serial.print(now);      Serial.print(',');
  Serial.print(pwmNow);   Serial.print(',');
  Serial.print(c);        Serial.print(',');
  Serial.println(rpm, 1);
}
