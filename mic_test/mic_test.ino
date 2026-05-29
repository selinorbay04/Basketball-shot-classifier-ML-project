/*
 * mic_test.ino  -  STEP 4: verify the INMP441 microphone
 * Basketball Shot Classifier  -  COMP_SCI 396/496
 *
 * WHAT IT DOES
 *   Reads the I2S microphone and prints the loudest sample it sees
 *   (called "audio_peak") about 60 times per second.
 *
 * HOW TO USE
 *   1. Upload this sketch to the ESP32.
 *   2. Open  Tools > Serial Plotter  and set the baud box to 115200.
 *   3. Quiet room -> small value.  Clap or talk -> big spikes.
 *   4. Now make the sounds that MATTER for the project, right next to the
 *      hoop, and note the peak each one produces:
 *        - a clang on the steel rim
 *        - a thud on the backboard
 *        - a swish through the net
 *        - normal background / talking (this is your "noise")
 *      You will use these numbers to choose AUDIO_THRESHOLD in
 *      shot_data_collector.ino (a value above background but below a swish).
 *
 * IMPORTANT
 *   This needs the "esp32 by Espressif Systems" board package, VERSION 2.0.17.
 *   (Newer 3.x versions changed the I2S code and this will not compile.)
 *
 * WIRING (INMP441 microphone module)
 *   VDD -> 3V3      GND -> GND      L/R -> GND
 *   SCK -> GPIO14   WS  -> GPIO15   SD  -> GPIO32
 */

#include <driver/i2s.h>

#define I2S_SCK     14
#define I2S_WS      15
#define I2S_SD      32
#define I2S_PORT    I2S_NUM_0
#define SAMPLE_RATE 16000

void i2sInit() {
  i2s_config_t cfg = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,   // L/R pin tied to GND
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = 0,
    .dma_buf_count = 8,
    .dma_buf_len = 256,
    .use_apll = false,
    .tx_desc_auto_clear = false,
    .fixed_mclk = 0
  };
  i2s_pin_config_t pins = {
    .mck_io_num   = I2S_PIN_NO_CHANGE,
    .bck_io_num   = I2S_SCK,
    .ws_io_num    = I2S_WS,
    .data_out_num = I2S_PIN_NO_CHANGE,
    .data_in_num  = I2S_SD
  };
  i2s_driver_install(I2S_PORT, &cfg, 0, NULL);
  i2s_set_pin(I2S_PORT, &pins);
}

void setup() {
  Serial.begin(115200);
  i2sInit();
}

void loop() {
  int32_t buf[256];
  size_t bytesRead = 0;
  i2s_read(I2S_PORT, buf, sizeof(buf), &bytesRead, portMAX_DELAY);
  int samples = bytesRead / sizeof(int32_t);

  static long windowMax = 0;
  static unsigned long windowStart = millis();

  for (int i = 0; i < samples; i++) {
    long s = buf[i] >> 8;
    if (s < 0) s = -s;
    if (s > windowMax) windowMax = s;
  }

  // every 2 seconds, print the max seen and reset
  if (millis() - windowStart >= 2000) {
    Serial.println(windowMax);
    windowMax = 0;
    windowStart = millis();
  }
}