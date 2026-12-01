// task2_speed_control.ino  -  ENGG*6090 Lab 2, Task 2 (manual s.4, lines 1170-1229)
// Task: the obstacle distance sets the speed. A closed loop (PI) on the
//       encoder speed holds that speed. Gains are tuned by trial and error (lab manual).
// Board:   Arduino Mega 2560 or Uno (lab manual "Arduino Mega or Uno board")
// Verified: compiles with arduino-cli 1.4.1, arduino:avr 1.8.7 (mega and uno).
//
// Wiring (pin tables below). USB unplugged and 12 V OFF while wiring.
//   Power:   bench supply (+), 12 V MAX -> breadboard (+) rail -> L293D pin 8 Vcc2 (lab manual)
//            bench supply (-) -> breadboard (-) rail. Arduino GND and L293D pins 4,5,12,13
//            go to that same rail = common ground (lab manual).
//            Arduino 5V -> L293D pin 16 Vcc1, HC-SR04 VCC, encoder VCC (brown).
//   L293D:   pin 1 Enable 1,2 <- D9 (PWM)   pin 2 Input 1 <- D8   pin 7 Input 2 <- D7
//            pin 3 Output 1 -> motor M+ (red)   pin 6 Output 2 -> motor M- (black)
//            pin 9 Enable 3,4 -> GND (right half not used, keep it off)
//   HC-SR04: Trig <- D5, Echo -> D6 (same as Task 1)
//   Encoder: CH.A (blue) -> D2 (interrupt)  CH.B (purple) -> D3  GND (green) -> GND
//
// Every 100 ms the loop does 5 things:
//   1. Ping the HC-SR04. Distance = median of the last 3 pings (kills single spikes).
//   2. Distance -> band -> speed setpoint (lab manual):
//        band 0:        d <= 50 cm  -> SP_LOW_RPM   ("low speed")
//        band 1:  50 < d <= 150 cm  -> SP_MED_RPM   ("medium to high speed")
//        band 2:        d >  150 cm -> SP_MAX_RPM   ("max")
//   3. Encoder -> measured output-shaft rpm with eq. 2.4.
//   4. PI controller: pwm = KP*e + KI*(sum of e*dt), e = setpoint - measured rpm.
//   5. analogWrite(D9, pwm) -> L293D Enable 1,2. IN1 HIGH + IN2 LOW = forward (lab manual).
//
// Serial: 115200 baud (9600 is too slow for 10 rows/s plus commands).
// CSV: lines starting with # are comments, then ONE header line, then numbers:
//   t_ms,dist_cm,dist_f,band,sp_rpm,rpm,pwm,counts,kp,ki
//   dist_cm = raw ping (-1 = no echo), dist_f = filtered distance that picks the band,
//   band = 0/1/2 (-1 = fixed setpoint mode), rpm = measured output-shaft rpm,
//   counts = net CH.A edges (+ when A leads B), kp/ki = gains in use on that row.
//
// Tuning over Serial. Type a command, press Enter. Use the Serial Monitor input line (115200 baud).
//   p0.8  set KP          i5    set KI (i0 = P only)
//   l40   set SP_LOW      m90   set SP_MED      h130  set SP_MAX   (all in rpm)
//   s80   fixed setpoint 80 rpm, distance ignored (clean step tests)
//   a     back to auto (distance sets the setpoint)
//   x     stop the motor (same as s0)           ?     print the settings
//   Each command prints a "# ..." line, so the log records every change.

// ---------- Pins (same on Mega and Uno) ----------
const int PIN_TRIG  = 5;    // HC-SR04 Trig (lab manual "e.g., pin 5")
const int PIN_ECHO  = 6;    // HC-SR04 Echo (lab manual "e.g., pin 6")
const int PIN_EN    = 9;    // L293D pin 1, Enable 1,2. PWM pin on Mega and Uno (490 Hz)
const int PIN_IN1   = 8;    // L293D pin 2, Input 1
const int PIN_IN2   = 7;    // L293D pin 7, Input 2
const int PIN_ENC_A = 2;    // encoder CH.A. Interrupt pin on Mega (INT4) AND Uno (INT0)
const int PIN_ENC_B = 3;    // encoder CH.B. Read inside the interrupt for direction

// ---------- Encoder and gearbox: CHECK ON THE BENCH with encoder_check ----------
// Motor: Cytron SPG30E-20K. Lab manual "DC geared motor (20:1 ratio)";
// motor manual photo label "SPG30-20K 185RPM".
// The encoder pulses per rev (PPR) are AMBIGUOUS in the motor manual:
//   text lab manual:   "3 counts per revolution of the rear shaft"  (old text, never updated)
//   list lab manual: in the PDF (page 3) "3 pulses" and "60 counts" are STRUCK THROUGH.
//                The live values are "7 pulses per rear shaft revolution, single-channel"
//                and "140 counts per main shaft revolution for 1:20".
// We use 7 x 20 = 140 CH.A rising edges per OUTPUT-shaft revolution.
// If encoder_check shows a different number, change ENC_PPR_MOTOR (or GEAR_RATIO).
const float ENC_PPR_MOTOR = 7.0;     // CH.A pulses per motor (rear) shaft rev
const float GEAR_RATIO    = 20.0;    // motor revs per output-shaft rev
const float COUNTS_PER_OUT_REV = ENC_PPR_MOTOR * GEAR_RATIO;   // 140 = "PPR" in eq. 2.4

// ---------- Speed bands (lab manual) ----------
const float EDGE_CM[2] = { 50.0, 150.0 };   // band edges
const float HYST_CM = 2.0;    // switch only 2 cm past an edge, so the band does not
                              // flicker at 50 cm. Set 0.0 to follow the manual exactly.
// Setpoints in OUTPUT-shaft rpm. Placeholders: no-load top speed is about 185 rpm
// at 12 V (motor label), less after the L293D voltage drop. After motor_open_loop,
// set SP_MAX_RPM to about 90% of the top speed you measured at PWM 255.
float SP_LOW_RPM = 40.0;
float SP_MED_RPM = 90.0;
float SP_MAX_RPM = 130.0;
const bool MAX_BAND_FULL_PWM = false;   // true = band 2 just outputs PWM 255 (open loop)

// ---------- Controller ----------
// Starting gains from a simulation with K = 0.62 rpm per PWM count and a 60 ms
// motor time constant. Replace them with your own trial-and-error values.
float KP = 0.5;               // PWM counts per rpm of error
float KI = 5.0;               // PWM counts per (rpm x second) of summed error
const unsigned long CONTROL_MS = 100;   // loop period. 100 ms = 14 edges at 60 rpm
const int PWM_MAX = 255;      // analogWrite range is 0..255

// ---------- Ultrasonic ----------
const float SOUND_CM_PER_US = 0.0343;          // lab manual
const unsigned long ECHO_TIMEOUT_US = 30000UL; // > 400 cm round trip (23 ms)
const float FAR_CM = 400.0;   // used after MISSES_FOR_FAR pings with no echo
const int MISSES_FOR_FAR = 3; // (no echo usually means nothing within 4 m)

// ---------- Encoder counters, written by the interrupt ----------
volatile unsigned long encCount = 0;   // all CH.A rising edges since reset
volatile unsigned long encLastUs = 0;  // micros() at the newest edge
volatile long encNet = 0;              // +1 per edge when A leads B, -1 when B leads A

// Runs on every rising edge of CH.A.
// Manual Fig. 2.18: when A leads B, B is still LOW at A's rising edge.
void onEncA() {
  encCount++;
  encLastUs = micros();
  if (digitalRead(PIN_ENC_B) == LOW) encNet++; else encNet--;
}

// ---------- Other state ----------
unsigned long lastMs = 0;
unsigned long lastUs = 0;
unsigned long prevCount = 0;     // encCount at the last speed sample
unsigned long prevEdgeUs = 0;    // encLastUs at the last speed sample
float rpm = 0;                   // latest measured speed
float integ = 0;                 // integral part of the output, in PWM counts
int band = 2;
bool fixedMode = false;
float fixedSp = 0;

float dBuf[3];
int dIdx = 0;
bool dStarted = false;
int misses = 0;
float dLastGood = FAR_CM;

char cmd[16];
int cmdLen = 0;
unsigned long lastCharMs = 0;

// ---------- Ultrasonic ----------
// One ping. Returns cm, or -1 if no echo.
// pulseInLong (not pulseIn): it times with micros(), so the encoder interrupts
// firing during the echo do not shorten the reading.
float pingCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long echoUs = pulseInLong(PIN_ECHO, HIGH, ECHO_TIMEOUT_US);
  if (echoUs == 0) return -1;
  return SOUND_CM_PER_US * echoUs / 2.0;          // s = v*t/2 (lab manual)
}

float median3(float a, float b, float c) {
  return max(min(a, b), min(max(a, b), c));
}

// Raw ping -> distance used for the band.
float filterDistance(float d) {
  if (d < 0) {                                    // no echo
    misses++;
    return (misses >= MISSES_FOR_FAR) ? FAR_CM : dLastGood;
  }
  misses = 0;
  if (!dStarted) {                                // fill the buffer with the first reading
    dBuf[0] = dBuf[1] = dBuf[2] = d;
    dStarted = true;
  }
  dBuf[dIdx] = d;
  dIdx = (dIdx + 1) % 3;
  dLastGood = median3(dBuf[0], dBuf[1], dBuf[2]);
  return dLastGood;
}

// Distance -> band 0/1/2. Each edge moves by HYST_CM away from the current band,
// so the band changes only when the distance is clearly past the edge.
int updateBand(float d) {
  int b = 0;
  for (int i = 0; i < 2; i++) {
    float edge = EDGE_CM[i] + ((band > i) ? -HYST_CM : HYST_CM);
    if (d > edge) b++;
  }
  band = b;
  return band;
}

float setpointFor(int b) {
  if (b == 0) return SP_LOW_RPM;
  if (b == 1) return SP_MED_RPM;
  return SP_MAX_RPM;
}

// ---------- Speed: eq. 2.4, rpm = 60 * n / (PPR * dt) ----------
//   n  = new CH.A edges since the last sample
//   dt = time from the newest edge of the last sample to the newest edge now.
//        Edge to edge, so n and dt always match: no +/-1 count rounding error.
//   PPR = COUNTS_PER_OUT_REV, so the result is OUTPUT-shaft rpm.
float measureRpm(float loopDtS) {
  noInterrupts();                      // copy the two counters as one consistent pair
  unsigned long c = encCount;
  unsigned long tEdge = encLastUs;
  interrupts();

  unsigned long n = c - prevCount;
  if (n > 0) {
    unsigned long dtUs = tEdge - prevEdgeUs;
    prevCount = c;
    prevEdgeUs = tEdge;
    // After a long stop the "last edge" is old. Fall back to the plain loop period.
    if (dtUs > 3UL * CONTROL_MS * 1000UL) return 60.0 * n / (COUNTS_PER_OUT_REV * loopDtS);
    return 60.0e6 * n / (COUNTS_PER_OUT_REV * dtUs);
  }
  // No new edge: the shaft turns slower than 1 edge per (now - last edge).
  // Use that as a ceiling. It falls toward 0 while the shaft stays still.
  unsigned long sinceUs = micros() - prevEdgeUs;
  if (sinceUs > 500000UL) return 0;
  float ceiling = 60.0e6 / (COUNTS_PER_OUT_REV * sinceUs);
  return min(rpm, ceiling);
}

// ---------- PI controller ----------
int computePwm(float sp, float meas, float dtS) {
  if (sp <= 0) { integ = 0; return 0; }
  if (!fixedMode && band == 2 && MAX_BAND_FULL_PWM) return PWM_MAX;

  float err = sp - meas;
  float p = KP * err;
  float iNew = integ + KI * err * dtS;
  float u = p + iNew;
  // Anti-windup: while the output is stuck at a limit and the error pushes it
  // further out, stop adding to the integral. Otherwise it "winds up" and overshoots.
  bool pushHigh = (u > PWM_MAX) && (err > 0);
  bool pushLow  = (u < 0) && (err < 0);
  if (!pushHigh && !pushLow) integ = iNew;
  u = p + integ;
  if (u > PWM_MAX) u = PWM_MAX;
  if (u < 0) u = 0;
  return (int)(u + 0.5);
}

void setMotor(int pwm) {
  digitalWrite(PIN_IN1, HIGH);         // forward: Input 1 HIGH, Input 2 LOW (lab manual)
  digitalWrite(PIN_IN2, LOW);
  analogWrite(PIN_EN, pwm);            // speed: PWM on Enable 1,2 (lab manual)
}

// ---------- Serial commands ----------
void printSettings() {
  Serial.print("# kp=");      Serial.print(KP, 3);
  Serial.print(" ki=");       Serial.print(KI, 3);
  Serial.print(" sp_low=");   Serial.print(SP_LOW_RPM, 1);
  Serial.print(" sp_med=");   Serial.print(SP_MED_RPM, 1);
  Serial.print(" sp_max=");   Serial.print(SP_MAX_RPM, 1);
  Serial.print(" mode=");
  if (fixedMode) { Serial.print("fixed sp="); Serial.println(fixedSp, 1); }
  else Serial.println("auto");
}

void runCommand() {
  if (cmdLen == 0) return;
  cmd[cmdLen] = '\0';
  cmdLen = 0;
  char c = tolower(cmd[0]);
  float v = atof(cmd + 1);
  switch (c) {
    case 'p': KP = v; break;
    case 'i': KI = v; if (KI == 0) integ = 0; break;   // i0 = pure P control
    case 'l': SP_LOW_RPM = v; break;
    case 'm': SP_MED_RPM = v; break;
    case 'h': SP_MAX_RPM = v; break;
    case 's': fixedMode = true; fixedSp = v; break;
    case 'a': fixedMode = false; break;
    case 'x': fixedMode = true; fixedSp = 0; break;
    case '?': break;
    default:
      Serial.print("# unknown command: ");
      Serial.println(cmd);
      return;
  }
  printSettings();
}

// Collect typed characters. A command runs on Enter, or 200 ms after the
// last character (for Serial Monitor set to "No line ending").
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
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_EN, OUTPUT);
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_ENC_A, INPUT_PULLUP);    // encoder outputs are open-drain (motor manual p.8)
  pinMode(PIN_ENC_B, INPUT_PULLUP);    // weak internal pull-up; add 1 kOhm to 5V if counts are missed
  setMotor(0);

  Serial.begin(115200);
  Serial.println("# ENGG*6090 Lab 2 Task 2: distance -> speed band -> PI speed control.");
  Serial.print("# COUNTS_PER_OUT_REV=");  Serial.print(COUNTS_PER_OUT_REV, 1);
  Serial.print(" CONTROL_MS=");           Serial.print(CONTROL_MS);
  Serial.print(" HYST_CM=");              Serial.println(HYST_CM, 1);
  printSettings();
  Serial.println("# Commands: p<KP> i<KI> l/m/h<rpm> s<rpm> a x ?  (motor starts in 2 s)");
  Serial.println("t_ms,dist_cm,dist_f,band,sp_rpm,rpm,pwm,counts,kp,ki");

  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), onEncA, RISING);
  delay(2000);                         // hands clear before the motor can start
  prevEdgeUs = micros();
  lastUs = micros();
  lastMs = millis();
}

void loop() {
  handleSerial();

  unsigned long nowMs = millis();
  if (nowMs - lastMs < CONTROL_MS) return;
  lastMs = nowMs;
  unsigned long nowUs = micros();
  float dtS = (nowUs - lastUs) / 1.0e6;
  lastUs = nowUs;

  float dRaw  = pingCm();                          // 1. distance
  float dFilt = filterDistance(dRaw);
  updateBand(dFilt);                               // 2. band + setpoint
  float sp = fixedMode ? fixedSp : setpointFor(band);
  rpm = measureRpm(dtS);                           // 3. speed
  int pwm = computePwm(sp, rpm, dtS);              // 4. controller
  setMotor(pwm);                                   // 5. drive

  noInterrupts();
  long net = encNet;
  interrupts();

  Serial.print(nowMs);                        Serial.print(',');
  Serial.print(dRaw, 1);                      Serial.print(',');
  Serial.print(dFilt, 1);                     Serial.print(',');
  Serial.print(fixedMode ? -1 : band);        Serial.print(',');
  Serial.print(sp, 1);                        Serial.print(',');
  Serial.print(rpm, 1);                       Serial.print(',');
  Serial.print(pwm);                          Serial.print(',');
  Serial.print(net);                          Serial.print(',');
  Serial.print(KP, 3);                        Serial.print(',');
  Serial.println(KI, 3);
}
