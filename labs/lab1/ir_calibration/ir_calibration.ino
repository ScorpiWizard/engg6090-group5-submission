// ir_calibration.ino  -  ENGG*6090 Lab 1, Deliverable Section 1 item 2
// Task: calibrate the IR sensor and check its accuracy.
// Board:   Arduino Mega or Mega 2560
// Sensor:  the manual's sample targets the GP2D12; the lab sensor was the GP2Y0A02YK0F.
// Verified: compiles with arduino-cli 1.4.1, arduino:avr 1.8.7.
//
// Circuit: same as ex3 (sensor Vo on A0, LED on pin 7 active-low).
//
// How to use (Serial Monitor, 9600 baud):
//   1. Put white paper at a known distance. Measure it with a ruler.
//   2. Type that distance in cm (e.g. 30) and press Enter.
//   3. The sketch takes 50 readings, averages them, and prints one CSV line:
//        true_cm,raw_avg,volts,est_cm,error_cm
//   4. Repeat for 5+ distances between 10 and 80 cm.
//   5. Copy the CSV lines into a file on the Mac and run
//        python3 fit_ir_curve.py my_ir_data.csv
//      Paste the new FIT_A and FIT_B below and upload again.
//
// Why this is more accurate than one reading:
//   - Averaging many samples cuts random noise.
//   - Fitting YOUR sensor's curve beats using the datasheet curve.
//
// Default FIT_A / FIT_B come from fit_ir_curve.py run on manual Figure 1.12
// points: cm = 28.827 * V^-1.1513 (worst error 1.7 cm vs the figure).

const int SENSOR_PIN = A0;
const int LED_PIN = 7;
const int LED_ON  = LOW;             // active-low wiring
const int LED_OFF = HIGH;

const float VREF = 5.0;
const int SAMPLES = 50;

float FIT_A = 28.827;                // replace with your own fit
float FIT_B = -1.1513;

// Average SAMPLES readings. Returns the average raw ADC count (0..1023).
float readAverageRaw() {
  long sum = 0;
  for (int i = 0; i < SAMPLES; i++) {
    sum += analogRead(SENSOR_PIN);
    delay(2);                        // the sensor updates about every 40 ms, so spread the samples
  }
  return (float)sum / SAMPLES;
}

// Voltage -> distance using the power-law fit. Only valid for about 10-80 cm.
float voltsToCm(float volts) {
  if (volts <= 0.05) return -1;      // nothing seen, avoid dividing by ~0
  return FIT_A * pow(volts, FIT_B);
}

void clearSerialInput() {
  delay(20);
  while (Serial.available() > 0) Serial.read();
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LED_OFF);
  Serial.begin(9600);
  Serial.println("Type the true distance in cm, press Enter.");
  Serial.println("true_cm,raw_avg,volts,est_cm,error_cm");
}

void loop() {
  if (Serial.available() == 0) return;   // wait for input

  float trueCm = Serial.parseFloat();
  clearSerialInput();
  if (trueCm <= 0) {
    Serial.println("# need a distance above 0");
    return;
  }

  digitalWrite(LED_PIN, LED_ON);         // LED on while sampling
  float raw = readAverageRaw();
  digitalWrite(LED_PIN, LED_OFF);

  float volts = raw * VREF / 1023.0;
  float estCm = voltsToCm(volts);

  Serial.print(trueCm, 1);  Serial.print(',');
  Serial.print(raw, 1);     Serial.print(',');
  Serial.print(volts, 3);   Serial.print(',');
  Serial.print(estCm, 1);   Serial.print(',');
  Serial.println(estCm - trueCm, 1);
}
