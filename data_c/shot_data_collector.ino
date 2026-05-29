/*
 * shot_data_collector.ino  -  STEP 5: capture labeled shot data
 * Basketball Shot Classifier  -  COMP_SCI 396/496
 *
 * WHAT IT DOES
 *   Continuously watches the 2 piezo sensors and the microphone. When it
 *   detects a shot (an impact on a piezo, OR a loud-enough sound), it records
 *   a 1-second window of ALL THREE sensors at once and streams that window to
 *   the laptop. The Python script collect.py receives it and saves it.
 *
 *   This is the "segmentation / thresholding -> windowing" step from Lecture 5:
 *   a threshold crossing triggers a fixed 1-second window. Features (MFCCs,
 *   peaks, decay time, etc.) get computed LATER, from the saved raw windows.
 *
 * BEFORE YOU RUN THIS
 *   1. Run piezo_test.ino and note the piezo resting + tap values.
 *   2. Run mic_test.ino and note the audio background + swish values.
 *   3. Set PIEZO_THRESHOLD and AUDIO_THRESHOLD below using those numbers.
 *
 * IMPORTANT
 *   Needs the "esp32 by Espressif Systems" board package, VERSION 2.0.17.
 *
 * WIRING
 *   Piezo 1 (rim)        signal node -> GPIO 34
 *   Piezo 2 (backboard)  signal node -> GPIO 35
 *   INMP441:  VDD->3V3  GND->GND  L/R->3V3  SCK->GPIO14  WS->GPIO15  SD->GPIO32
 *   Note: L/R is on 3V3 (right channel) — do NOT connect it to GND.
 */

#include <driver/i2s.h>

// ----------------------------- PIN MAP -----------------------------
#define PIEZO1_PIN 34
#define PIEZO2_PIN 35
#define I2S_SCK    14
#define I2S_WS     15
#define I2S_SD     32
#define I2S_PORT   I2S_NUM_0

// ------------------------- CAPTURE SETTINGS -------------------------
#define AUDIO_SR     16000                  // audio samples per second
#define PIEZO_DECIM  8                      // piezo rate = AUDIO_SR / 8 = 2000 Hz
#define WINDOW_SEC   1                      // length of each capture window
#define N_AUDIO      (AUDIO_SR * WINDOW_SEC)       // 16000 audio samples
#define N_PIEZO      (N_AUDIO / PIEZO_DECIM)       // 2000  piezo samples (each)
#define CHUNK        PIEZO_DECIM                   // audio samples read per step
#define N_CHUNKS     (N_AUDIO / CHUNK)             // 2000  steps

// ---------------- TRIGGER SETTINGS  ***  TUNE THESE  *** -------------
// Separate thresholds because piezo2 picks up more I2S electrical noise.
// Both values were calibrated from piezo_test.ino and mic_test.ino.
int  PIEZO1_THRESHOLD = 600;    // rim     (GPIO 34)
int  PIEZO2_THRESHOLD = 2500;   // backboard (GPIO 35) — higher due to I2S crosstalk
long AUDIO_THRESHOLD  = 1500000; // 24-bit units — catches swishes the piezos miss
// After a capture, ignore new triggers for this long so one shot does not
// fire several times (rim ringing, the ball bouncing, etc.).
#define COOLDOWN_MS  1200

// ------------------------------ BUFFERS -----------------------------
int32_t audioBuf[N_AUDIO];
int16_t piezo1Buf[N_PIEZO];
int16_t piezo2Buf[N_PIEZO];

void i2sInit() {
  i2s_config_t cfg = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = AUDIO_SR,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format       = I2S_CHANNEL_FMT_ONLY_RIGHT,  // L/R pin is on 3V3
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

// Throw away any audio still sitting in the I2S buffer, so the next capture
// starts with fresh, live audio instead of stale samples.
void drainI2S() {
  int32_t tmp[256];
  size_t n;
  do {
    i2s_read(I2S_PORT, tmp, sizeof(tmp), &n, 0);   // timeout 0 = non-blocking
  } while (n > 0);
}

void setup() {
  Serial.begin(500000);
  delay(300);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  i2sInit();
  Serial.println("#READY shot_data_collector v1");
}

void captureAndSend(const char* trig) {
  drainI2S();

  // ---- record 1 second of all three sensors, time-aligned ----
  // i2s_read blocks until CHUNK fresh audio samples exist, which paces this
  // loop at exactly the audio sample rate. We grab the two piezo readings
  // once per chunk, giving a steady 2000 Hz piezo rate.
  for (int c = 0; c < N_CHUNKS; c++) {
    int32_t raw[CHUNK];
    size_t n;
    i2s_read(I2S_PORT, raw, sizeof(raw), &n, portMAX_DELAY);
    for (int i = 0; i < CHUNK; i++) {
      audioBuf[c * CHUNK + i] = raw[i] >> 8;   // 24-bit signed audio value
    }
    piezo1Buf[c] = analogRead(PIEZO1_PIN);
    piezo2Buf[c] = analogRead(PIEZO2_PIN);
  }

  // ---- compute peaks for the metadata line ----
  long pkA = 0;
  for (int i = 0; i < N_AUDIO; i++) {
    long a = audioBuf[i];
    if (a < 0) a = -a;
    if (a > pkA) pkA = a;
  }
  int pk1 = 0, pk2 = 0;
  for (int i = 0; i < N_PIEZO; i++) {
    if (piezo1Buf[i] > pk1) pk1 = piezo1Buf[i];
    if (piezo2Buf[i] > pk2) pk2 = piezo2Buf[i];
  }

  // ---- stream the event to the laptop ----
  Serial.println("#EVT");
  Serial.print("#META sr_audio="); Serial.print(AUDIO_SR);
  Serial.print(" sr_piezo=");      Serial.print(AUDIO_SR / PIEZO_DECIM);
  Serial.print(" n_audio=");       Serial.print(N_AUDIO);
  Serial.print(" n_piezo=");       Serial.print(N_PIEZO);
  Serial.print(" peak_audio=");    Serial.print(pkA);
  Serial.print(" peak_p1=");       Serial.print(pk1);
  Serial.print(" peak_p2=");       Serial.print(pk2);
  Serial.print(" trig=");          Serial.println(trig);

  Serial.println("#A");
  for (int i = 0; i < N_AUDIO; i++) Serial.println(audioBuf[i]);
  Serial.println("#P1");
  for (int i = 0; i < N_PIEZO; i++) Serial.println(piezo1Buf[i]);
  Serial.println("#P2");
  for (int i = 0; i < N_PIEZO; i++) Serial.println(piezo2Buf[i]);
  Serial.println("#EOE");
}

void loop() {
  // (1) MANUAL trigger -- the laptop sends the character 'T'.
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'T' || c == 't') {
      captureAndSend("manual");
      delay(COOLDOWN_MS);
      drainI2S();
      return;
    }
  }

  // (2) PIEZO trigger -- an impact on the rim or the backboard.
  int p1 = analogRead(PIEZO1_PIN);
  int p2 = analogRead(PIEZO2_PIN);
  if (p1 > PIEZO1_THRESHOLD || p2 > PIEZO2_THRESHOLD) {
    captureAndSend(p1 >= p2 ? "piezo1" : "piezo2");
    delay(COOLDOWN_MS);
    drainI2S();
    return;
  }

  // (3) AUDIO trigger -- a sound loud enough to be a shot.
  //     A clean swish barely moves the piezos, so we also listen for it.
  int32_t chunk[128];
  size_t n;
  i2s_read(I2S_PORT, chunk, sizeof(chunk), &n, 0);   // non-blocking
  int samples = n / sizeof(int32_t);
  long pk = 0;
  for (int i = 0; i < samples; i++) {
    long a = chunk[i] >> 8;
    if (a < 0) a = -a;
    if (a > pk) pk = a;
  }
  if (pk > AUDIO_THRESHOLD) {
    captureAndSend("audio");
    delay(COOLDOWN_MS);
    drainI2S();
  }
}
