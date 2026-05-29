/*
 * piezo_test.ino  -  STEP 3: verify the two piezo sensors
 * Basketball Shot Classifier  -  COMP_SCI 396/496
 *
 * WHAT IT DOES
 *   Prints both piezo readings about 200 times per second.
 *
 * HOW TO USE
 *   1. Upload this sketch to the ESP32.
 *   2. Open  Tools > Serial Plotter  and set the baud box to 115200.
 *   3. At rest, both traces sit near 0.
 *   4. Tap the surface near piezo 1  -> the "P1" trace spikes.
 *      Tap the surface near piezo 2  -> the "P2" trace spikes.
 *   5. WRITE DOWN two numbers:
 *        (a) the resting value (the noise floor with nobody touching it)
 *        (b) a typical value for a light tap
 *      You will use these to choose PIEZO_THRESHOLD in shot_data_collector.ino.
 *
 * NOTE
 *   A piezo only pushes the ADC pin in the positive direction, so taps show
 *   up as upward spikes only. That is expected and totally fine for us.
 *
 * WIRING (see the wiring table in the project instructions)
 *   Piezo 1 (rim)        signal node -> GPIO 34
 *   Piezo 2 (backboard)  signal node -> GPIO 35
 */

#define PIEZO1_PIN 34   // rim
#define PIEZO2_PIN 35   // backboard

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);          // readings range 0..4095
  analogSetAttenuation(ADC_11db);    // lets the ADC see the full ~0..3.3 V range
}

void loop() {
  int p1 = analogRead(PIEZO1_PIN);
  int p2 = analogRead(PIEZO2_PIN);

  // Format "P1:<value>,P2:<value>" is what the Arduino Serial Plotter expects
  // to draw two separate, labeled traces.
  Serial.print("P1:");
  Serial.print(p1);
  Serial.print(",P2:");
  Serial.println(p2);

  delay(5);   // ~200 readings per second
}
