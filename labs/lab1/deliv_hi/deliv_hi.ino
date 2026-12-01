// deliv_hi.ino  -  ENGG*6090 Lab 1, Deliverable Section 1 item 1 ("HI" question)
// Task: blink "HI" in Morse code, using the same timing rules as the SOS part.
// Board:   Arduino Mega or Mega 2560
// Verified: compiles with arduino-cli 1.4.1, arduino:avr 1.8.7.
//
// Circuit: EX1 LED (Figure 1.8) on pin 7. ACTIVE-LOW (LOW = on).
//
// Morse (international):  H = . . . .    I = . .
// Timings reuse the manual's SOS rules (our choice; the manual does not give HI timings):
//   dot = 200 ms on, 200 ms off
//   H = 4 dots = 1.6 s
//   pause 400 ms
//   I = 2 dots = 0.8 s
//   off 1.2 s, then repeat
// One full cycle = 1.6 + 0.4 + 0.8 + 1.2 = 4.0 s.
//
// Design idea for the report: store each letter as a string of '.' and '-'
// and loop over it. Then any word is just data, no new functions needed.

const int LED_PIN = 7;
const int LED_ON  = LOW;
const int LED_OFF = HIGH;

const int DOT_MS    = 200;
const int DASH_MS   = 600;
const int GAP_MS    = 200;
const int LETTER_MS = 400;
const int END_MS    = 1200;

// Each letter of the word, written as dots and dashes.
const char* WORD[] = { "....", ".." };   // H, I
const char* NAMES[] = { "H", "I" };
const int LETTERS = 2;

void blink(int onMs) {
  digitalWrite(LED_PIN, LED_ON);
  delay(onMs);
  digitalWrite(LED_PIN, LED_OFF);
  delay(GAP_MS);
}

// Play one letter, e.g. "...." -> four short blinks.
void playLetter(const char* code) {
  for (int i = 0; code[i] != '\0'; i++) {
    blink(code[i] == '-' ? DASH_MS : DOT_MS);
  }
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LED_OFF);
  Serial.begin(9600);
}

void loop() {
  for (int k = 0; k < LETTERS; k++) {
    Serial.println(NAMES[k]);
    playLetter(WORD[k]);
    if (k < LETTERS - 1) delay(LETTER_MS);   // pause between letters, not after the last
  }
  delay(END_MS);
}
