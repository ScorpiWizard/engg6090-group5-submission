// ex2_button.ino  -  ENGG*6090 Lab 1, EX2
// Task (manual 2.3.2): LED ON while the pushbutton is pressed, OFF otherwise.
//                      Print "Button pressed!" or "Button released!".
// Board:   Arduino Mega or Mega 2560
// Verified: compiles with arduino-cli 1.4.1, arduino:avr 1.8.7.
//
// Circuit (manual Figure 1.9), wire with USB UNPLUGGED:
//   Mega 5V -> one leg of the pushbutton
//   other leg of the pushbutton -> Mega pin 10
//   pin 10 -> 10 kOhm resistor -> GND   (this is the "pull-down")
// Pull-down = a resistor that holds the pin at 0 V (LOW) when the button is open.
//   Released -> pin 10 reads LOW. Pressed -> pin 10 reads HIGH.
// LED: keep the ex1 circuit (Figure 1.8) on pin 7. ACTIVE-LOW (LOW = on).
//
// Printing: this prints only when the state CHANGES, so the monitor
// does not scroll 10 lines a second. Set PRINT_EVERY_LOOP to true to
// print every 100 ms like the manual's sample.

const int LED_PIN = 7;
const int BUTTON_PIN = 10;
const int LED_ON  = LOW;
const int LED_OFF = HIGH;

const bool PRINT_EVERY_LOOP = false;

int lastState = -1;                  // -1 = "nothing printed yet"

void setup() {
  pinMode(LED_PIN, OUTPUT);
  pinMode(BUTTON_PIN, INPUT);        // plain INPUT: the external 10k pull-down does the work
  digitalWrite(LED_PIN, LED_OFF);
  Serial.begin(9600);
}

void loop() {
  int buttonState = digitalRead(BUTTON_PIN);

  if (buttonState == HIGH) {
    digitalWrite(LED_PIN, LED_ON);
  } else {
    digitalWrite(LED_PIN, LED_OFF);
  }

  if (PRINT_EVERY_LOOP || buttonState != lastState) {
    if (buttonState == HIGH) {
      Serial.println("Button pressed!");
    } else {
      Serial.println("Button released!");
    }
    lastState = buttonState;
  }

  delay(100);                        // also acts as a crude debounce (ignores contact bounce)
}
