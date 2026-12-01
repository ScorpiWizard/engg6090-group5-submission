// ex1b_blink_n_times.ino  -  ENGG*6090 Lab 1, EX1 step 5
// Task (manual 2.3.1): type a number N in Serial Monitor.
//                      LED blinks N times: 500 ms ON, 1 s OFF.
// Board:   Arduino Mega or Mega 2560
// Verified: compiles with arduino-cli 1.4.1, arduino:avr 1.8.7.
//
// Circuit: same as ex1a (Figure 1.8). LED cathode on pin 7. ACTIVE-LOW (LOW = on).
//
// Serial Monitor: 9600 baud. Any line ending setting works.
//
// Fix vs the manual's sample code:
//   The manual calls Serial.parseInt() and leaves the Enter key (newline)
//   in the buffer. On the next loop that newline makes parseInt() wait 1 s
//   and return 0, so you see an extra "You entered 0".
//   Here we throw away the rest of the line after reading the number.

const int LED_PIN = 7;
const int LED_ON  = LOW;    // active-low wiring
const int LED_OFF = HIGH;

const int ON_MS  = 500;
const int OFF_MS = 1000;

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LED_OFF);
  Serial.begin(9600);
}

// Remove leftover characters (newline, carriage return, spaces).
void clearSerialInput() {
  delay(20);                          // let the rest of the line arrive
  while (Serial.available() > 0) {
    Serial.read();
  }
}

void loop() {
  Serial.println("Please enter a number:");

  while (Serial.available() == 0) {
    // wait here until you type something and press Enter
  }

  long n = Serial.parseInt();         // reads digits, stops at the first non-digit
  clearSerialInput();

  Serial.print("You entered\t");
  Serial.println(n);

  if (n <= 0) {
    Serial.println("Need a whole number above 0.");
    return;                           // go back to the top of loop()
  }

  for (long i = 1; i <= n; i++) {
    digitalWrite(LED_PIN, LED_ON);
    delay(ON_MS);
    digitalWrite(LED_PIN, LED_OFF);
    delay(OFF_MS);
    Serial.print("blink ");
    Serial.println(i);
  }
}
