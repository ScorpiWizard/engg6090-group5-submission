// ex3_ir_sensor.ino  -  ENGG*6090 Lab 1, EX3
// Task (manual 2.3.3): read the Sharp IR sensor on A0 every 1 s,
//                      print the voltage, LED ON when the object is closer than 40 cm.
// Sensor:  the manual's sample targets the GP2D12; the lab sensor was the GP2Y0A02YK0F.
// Board:   Arduino Mega or Mega 2560
// Verified: compiles with arduino-cli 1.4.1, arduino:avr 1.8.7.
//
// Circuit (manual Figure 1.10), wire with USB UNPLUGGED:
//   Sensor pin 1 Vo  -> Mega A0  (and oscilloscope channel 1)
//   Sensor pin 2 GND -> Mega GND (scope ground clip here too)
//   Sensor pin 3 Vcc -> Mega 5V
//   LED: keep the ex1 circuit (Figure 1.8) on pin 7. ACTIVE-LOW (LOW = on).
//
// How the sensor behaves (manual Figure 1.12):
//   closer object -> HIGHER voltage (between 10 and 80 cm).
//   40 cm is about 0.75 V. So "closer than 40 cm" means V > 0.75.
//   Under ~10 cm the voltage drops again, so very close objects read like far ones.
//
// Two fixes vs the manual's sample code (manual lines "if (vol>0.7)"):
//   1. The sample writes HIGH to turn the LED "on". With the active-low
//      wiring from EX1, HIGH turns it OFF. Here LED_ON = LOW.
//   2. 0.7 V is about 43 cm on Figure 1.12, not 40 cm. Here the threshold is 0.75 V.
//      Change THRESHOLD_V after you calibrate your own sensor.

const int SENSOR_PIN = A0;
const int LED_PIN = 7;
const int LED_ON  = LOW;
const int LED_OFF = HIGH;

const float VREF = 5.0;              // ADC reference: the Mega's 5 V
const float THRESHOLD_V = 0.75;      // ~40 cm on Figure 1.12

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LED_OFF);
  Serial.begin(9600);
  Serial.println("raw\tvolts\tLED");
}

void loop() {
  // analogRead gives 0..1023 for 0..5 V (10-bit ADC, about 4.9 mV per step).
  int raw = analogRead(SENSOR_PIN);
  float volts = raw * VREF / 1023.0;  // same scaling as the manual

  bool isClose = (volts > THRESHOLD_V);
  digitalWrite(LED_PIN, isClose ? LED_ON : LED_OFF);

  Serial.print(raw);
  Serial.print('\t');
  Serial.print(volts, 3);            // 3 decimals, easier to compare with the DMM
  Serial.print('\t');
  Serial.println(isClose ? "ON (<40 cm)" : "off");

  delay(1000);                       // read once per second
}
