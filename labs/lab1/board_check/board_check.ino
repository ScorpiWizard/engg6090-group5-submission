// board_check.ino  -  ENGG*6090 Lab 1, step 0 (not in the manual)
// Purpose: prove the Mac can upload to the Mega and read Serial,
//          BEFORE you wire anything. Needs no breadboard.
// Board:   Arduino Mega or Mega 2560 (FQBN arduino:avr:mega)
// Verified: compiles with arduino-cli 1.4.1, arduino:avr 1.8.7.
//
// What you should see:
//   - The small on-board LED marked "L" blinks once per second.
//   - Serial Monitor at 9600 baud prints "alive 1", "alive 2", ...

const int ONBOARD_LED = LED_BUILTIN;  // pin 13 on the Mega, wired to the "L" LED on the board

unsigned long count = 0;

void setup() {
  pinMode(ONBOARD_LED, OUTPUT);
  Serial.begin(9600);                 // must match the baud set in Serial Monitor
  Serial.println("Mega is alive. Lab 1 board check.");
}

void loop() {
  digitalWrite(ONBOARD_LED, HIGH);    // on-board LED is active-HIGH (HIGH = on)
  delay(500);
  digitalWrite(ONBOARD_LED, LOW);
  delay(500);

  count++;
  Serial.print("alive ");
  Serial.println(count);
}
