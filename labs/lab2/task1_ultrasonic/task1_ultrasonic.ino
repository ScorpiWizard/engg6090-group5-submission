// task1_ultrasonic.ino  -  ENGG*6090 Lab 2, Task 1 (manual s.3, lines 1130-1167)
// Task: measure the distance to an obstacle with the HC-SR04 ultrasonic sensor.
// Board:   Arduino Mega 2560 or Uno (lab manual "Arduino Mega or Uno")
// Verified: compiles with arduino-cli 1.4.1, arduino:avr 1.8.7 (mega and uno).
//
// Circuit (manual s.3.2.1), wire it with the USB cable UNPLUGGED:
//   HC-SR04 VCC  -> Arduino 5V   (5 V only, lab manual)
//   HC-SR04 GND  -> Arduino GND
//   HC-SR04 Trig -> pin 5        (lab manual "e.g., pin 5")
//   HC-SR04 Echo -> pin 6        (lab manual "e.g., pin 6")
//
// How it works (manual s.2.3, lab manual):
//   1. Trig HIGH for 10 us -> the sensor sends 8 pulses of 40 kHz sound.
//   2. Echo goes HIGH for the round-trip time t (out AND back).
//   3. distance s = v * t / 2, with v = 343 m/s = 0.0343 cm/us.
//      Example from the manual: t = 588 us -> 0.0343 * 588 / 2 = 10 cm.
//
// Serial: 115200 baud. Output is CSV:
//   lines starting with # are comments, then ONE header line, then numbers.
//   t_ms,echo_us,dist_cm,tape_cm
//   dist_cm = -1 means no echo (nothing within ~4 m, or a wiring fault).
//
// Accuracy check: put a flat object (book, box) at a tape-measured distance.
//   Type that distance in cm in the Serial Monitor and press Enter.
//   Every row after that carries it in the tape_cm column (-1 = not set).
//   Type a new number when you move the object. Type 0 to clear it.
//   Compare dist_cm with tape_cm offline (for example in a spreadsheet).
//
// The on-board LED ("L") turns on when the obstacle is 50 cm or closer.
// That is the Task 2 "low speed" band, and it is visible on the board.

const int PIN_TRIG = 5;
const int PIN_ECHO = 6;
const int PIN_LED  = LED_BUILTIN;          // pin 13 on both boards, active-HIGH

const float SOUND_CM_PER_US = 0.0343;      // lab manual: 343 m/s at about 20 C
const unsigned long TIMEOUT_US = 30000UL;  // 30 ms: longer than a 400 cm round trip (23 ms)
const unsigned long PERIOD_MS = 100;       // one reading every 100 ms (sensor needs >= 60 ms)
const float LED_NEAR_CM = 50.0;

float tapeCm = -1;                         // true distance typed by you, -1 = not set
unsigned long lastMs = 0;

// Fire one ping. Returns the echo time in microseconds, 0 = no echo.
unsigned long pingEchoUs() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);                    // clean LOW before the pulse
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);                   // the 10 us trigger pulse (lab manual)
  digitalWrite(PIN_TRIG, LOW);
  return pulseIn(PIN_ECHO, HIGH, TIMEOUT_US);   // manual hint: use pulseIn() (lab manual)
}

// Read a number typed in the Serial Monitor (any line ending works).
void readTapeInput() {
  if (Serial.available() == 0) return;
  float v = Serial.parseFloat();           // reads digits until the first non-digit
  delay(5);
  while (Serial.available() > 0) Serial.read();   // drop the Enter key
  tapeCm = (v > 0) ? v : -1;
  Serial.print("# tape_cm set to ");
  Serial.println(tapeCm, 1);
}

void setup() {
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_TRIG, LOW);
  Serial.begin(115200);
  Serial.setTimeout(50);                   // parseFloat gives up 50 ms after the last digit
  Serial.println("# ENGG*6090 Lab 2 Task 1: HC-SR04 distance. Trig=5, Echo=6.");
  Serial.println("# Type the tape distance in cm + Enter to fill tape_cm. 0 clears it.");
  Serial.println("t_ms,echo_us,dist_cm,tape_cm");
}

void loop() {
  readTapeInput();

  if (millis() - lastMs < PERIOD_MS) return;
  lastMs = millis();

  unsigned long echoUs = pingEchoUs();
  float distCm = (echoUs == 0) ? -1.0 : SOUND_CM_PER_US * echoUs / 2.0;   // s = v*t/2

  digitalWrite(PIN_LED, (distCm > 0 && distCm <= LED_NEAR_CM) ? HIGH : LOW);

  Serial.print(lastMs);         Serial.print(',');
  Serial.print(echoUs);         Serial.print(',');
  Serial.print(distCm, 1);      Serial.print(',');
  Serial.println(tapeCm, 1);
}
