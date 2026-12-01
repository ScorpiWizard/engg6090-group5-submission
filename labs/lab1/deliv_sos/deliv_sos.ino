// deliv_sos.ino  -  ENGG*6090 Lab 1, Deliverable Section 1 item 1
// Task: blink SOS in Morse code with the manual's exact timings.
// Board:   Arduino Mega or Mega 2560
// Verified: compiles with arduino-cli 1.4.1, arduino:avr 1.8.7.
//
// Circuit: EX1 LED (Figure 1.8) on pin 7. ACTIVE-LOW (LOW = on).
//
// Timings from the manual, section 3 item 1:
//   S = 3 x (200 ms on, 200 ms off)  = 1.2 s
//   pause 400 ms
//   O = 3 x (600 ms on, 200 ms off)  = 2.4 s
//   pause 400 ms
//   S = 3 x (200 ms on, 200 ms off)  = 1.2 s
//   off 1.2 s, then repeat
// One full cycle = 1.2 + 0.4 + 2.4 + 0.4 + 1.2 + 1.2 = 6.8 s.

const int LED_PIN = 7;
const int LED_ON  = LOW;
const int LED_OFF = HIGH;

const int DOT_MS    = 200;   // short blink
const int DASH_MS   = 600;   // long blink (3 x dot)
const int GAP_MS    = 200;   // off time after every blink
const int LETTER_MS = 400;   // extra pause between letters
const int END_MS    = 1200;  // off time after the whole word

// One blink: ON for onMs, then OFF for GAP_MS.
void blink(int onMs) {
  digitalWrite(LED_PIN, LED_ON);
  delay(onMs);
  digitalWrite(LED_PIN, LED_OFF);
  delay(GAP_MS);
}

void letterS() { for (int i = 0; i < 3; i++) blink(DOT_MS); }
void letterO() { for (int i = 0; i < 3; i++) blink(DASH_MS); }

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LED_OFF);
  Serial.begin(9600);
}

void loop() {
  Serial.println("S");  letterS();  delay(LETTER_MS);
  Serial.println("O");  letterO();  delay(LETTER_MS);
  Serial.println("S");  letterS();
  delay(END_MS);
}
