// ex1a_blink.ino  -  ENGG*6090 Lab 1, EX1 step 4
// Task (manual 2.3.1): blink the LED 1 s ON, 1 s OFF.
// Board:   Arduino Mega or Mega 2560
// Verified: compiles with arduino-cli 1.4.1, arduino:avr 1.8.7.
//
// Circuit (manual Figure 1.8), wire it with the USB cable UNPLUGGED:
//   Mega 5V  ->  resistor (1 kOhm, or 200 Ohm for brighter)  ->  LED long leg (+, anode)
//   LED short leg (-, cathode)  ->  Mega pin 7
//
// ACTIVE-LOW: the LED sits between 5V and pin 7.
//   pin 7 LOW  (0 V) -> 5 V across LED+resistor -> LED ON
//   pin 7 HIGH (5 V) -> 0 V across it           -> LED OFF

const int LED_PIN = 7;

// Two names so the code reads the right way round with active-low wiring.
const int LED_ON  = LOW;
const int LED_OFF = HIGH;

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LED_OFF);   // start with the LED off
}

void loop() {
  digitalWrite(LED_PIN, LED_ON);
  delay(1000);                      // 1 s on
  digitalWrite(LED_PIN, LED_OFF);
  delay(1000);                      // 1 s off
}
