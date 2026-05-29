/*
 * centered_collector.ino
 * Basketball Shot Classifier  —  COMP_SCI 396/496
 *
 * WHAT IS DIFFERENT FROM shot_data_collector.ino
 * -----------------------------------------------
 * Every capture window is now CENTERED on the impact moment:
 *
 *   sample 0       →  sample 7999   =  0.5 s pre-trigger  (silence / approach)
 *   sample 8000                     =  the shot trigger point
 *   sample 8001    →  sample 15999  =  0.5 s post-trigger  (clang + decay)
 *
 * This is achieved by a rolling circular buffer that fills continuously
 * in the idle loop.  When a trigger fires, that pre-shot history is
 * prepended to 0.5 s of fresh post-trigger capture.
 *
 * WHY THIS MATTERS FOR ML
 * -----------------------
 *   - Every saved window has the same structure: silence → impact → decay.
 *   - Feature extraction (MFCCs, energy, rise time) can be computed
 *     relative to the known trigger position (always at index 8000 / 1000).
 *   - The pre-trigger silence confirms the sensor was quiet before the shot,
 *     making the label more trustworthy.
 *   - Rise time features become meaningful: you can measure exactly how fast
 *     the signal goes from silence to peak.
 *
 * IMPORTANT
 *   Needs "esp32 by Espressif Systems" board package VERSION 2.0.17.
 *   Use centered_collect.py (not collect.py) to receive this data.
 *   Wait about 1 second after the script connects before your first shot —
 *   the pre-trigger buffer needs 0.5 s to fill on startup.
 *
 * WIRING  (same pins as shot_data_collector.ino)
 *   Piezo 1 (rim)        → GPIO 34
 *   Piezo 2 (backboard)  → GPIO 35
 *   INMP441: VDD→3V3  GND→GND  L/R→3V3  SCK→GPIO14  WS→GPIO15  SD→GPIO32
 *   Note: L/R → 3V3 (right channel) based on the fix applied earlier.
 */

#include <driver/i2s.h>

// ——————————————————————— PIN MAP ————————————————————————————————
#define PIEZO1_PIN 34
#define PIEZO2_PIN 35
#define I2S_SCK    14
#define I2S_WS     15
#define I2S_SD     32
#define I2S_PORT   I2S_NUM_0

// ——————————————————————— CAPTURE SETTINGS ————————————————————————
#define AUDIO_SR     16000
#define PIEZO_SR     2000
#define CHUNK        8              // audio samples per I2S read (= 0.5 ms)
#define PRE_AUDIO    8000           // 0.5 s pre-trigger audio  samples
#define POST_AUDIO   8000           // 0.5 s post-trigger audio samples
#define N_AUDIO      (PRE_AUDIO + POST_AUDIO)    // 16000 total
#define PRE_PIEZO    1000           // 0.5 s pre-trigger piezo  samples (2 kHz)
#define POST_PIEZO   1000           // 0.5 s post-trigger piezo samples
#define N_PIEZO      (PRE_PIEZO + POST_PIEZO)    // 2000  total
#define POST_CHUNKS  (POST_AUDIO / CHUNK)         // 1000 I2S read steps

// ——————————————————————— TRIGGER THRESHOLDS  *** TUNE THESE *** ——
int  PIEZO1_THRESHOLD = 600;
int  PIEZO2_THRESHOLD = 2500;
long AUDIO_THRESHOLD  = 1500000;   // 24-bit units — same scale as mic_test
#define COOLDOWN_MS 1200

// ——————————————————————— PRE-TRIGGER RING BUFFERS ————————————————
// These are filled continuously in loop().  On a trigger, their contents
// are copied into the first half of the combined capture buffers.
int16_t  preAudio [PRE_AUDIO];    // rolling 0.5 s of audio  (int16)
uint16_t prePiezo1[PRE_PIEZO];    // rolling 0.5 s of piezo1 (uint16)
uint16_t prePiezo2[PRE_PIEZO];    // rolling 0.5 s of piezo2

int preAudioHead  = 0;            // next write position in preAudio[]
int prePiezoHead  = 0;
int preAudioCount = 0;            // samples currently stored (0 → PRE_AUDIO)
int prePiezoCount = 0;

// ——————————————————————— COMBINED CAPTURE BUFFERS ————————————————
// Layout after every capture:
//   audioCombined [0..7999]   = pre-trigger  (from ring buffer)
//   audioCombined [8000..15999]= post-trigger (fresh I2S capture)
//   same for piezo1/2
int16_t  audioCombined [N_AUDIO];
uint16_t piezo1Combined[N_PIEZO];
uint16_t piezo2Combined[N_PIEZO];

// ——————————————————————— I2S INIT ————————————————————————————————
void i2sInit() {
  i2s_config_t cfg = {
    .mode                 = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate          = AUDIO_SR,
    .bits_per_sample      = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format       = I2S_CHANNEL_FMT_ONLY_RIGHT,  // L/R pin → 3V3
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags     = 0,
    .dma_buf_count        = 8,
    .dma_buf_len          = 256,
    .use_apll             = false,
    .tx_desc_auto_clear   = false,
    .fixed_mclk           = 0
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

// ——————————————————————— HELPERS —————————————————————————————————
void drainI2S() {
  int32_t tmp[256]; size_t n;
  do { i2s_read(I2S_PORT, tmp, sizeof(tmp), &n, 0); } while (n > 0);
}

// Called after every capture + cooldown so the next shot starts fresh.
void resetPreBuffers() {
  preAudioHead = 0; preAudioCount = 0;
  prePiezoHead = 0; prePiezoCount = 0;
  drainI2S();
}

// ——————————————————————— CAPTURE + SEND ——————————————————————————
void captureAndSend(const char* trig) {

  // ① Copy pre-trigger audio ring buffer → audioCombined[0..PRE_AUDIO-1]
  //   The formula (head - count + i + 2*SIZE) % SIZE safely handles the
  //   circular wraparound without negative-modulo issues in C++.
  int audioZeros = PRE_AUDIO - preAudioCount;
  for (int i = 0; i < audioZeros; i++) audioCombined[i] = 0;
  for (int i = 0; i < preAudioCount; i++) {
    int idx = (preAudioHead - preAudioCount + i + 2 * PRE_AUDIO) % PRE_AUDIO;
    audioCombined[audioZeros + i] = preAudio[idx];
  }

  // ② Copy pre-trigger piezo ring buffers → piezo1/2Combined[0..PRE_PIEZO-1]
  int piezoZeros = PRE_PIEZO - prePiezoCount;
  for (int i = 0; i < piezoZeros; i++) {
    piezo1Combined[i] = 0;
    piezo2Combined[i] = 0;
  }
  for (int i = 0; i < prePiezoCount; i++) {
    int idx = (prePiezoHead - prePiezoCount + i + 2 * PRE_PIEZO) % PRE_PIEZO;
    piezo1Combined[piezoZeros + i] = prePiezo1[idx];
    piezo2Combined[piezoZeros + i] = prePiezo2[idx];
  }

  // ③ Capture 0.5 s of post-trigger data (blocking, fresh from DMA)
  for (int c = 0; c < POST_CHUNKS; c++) {
    int32_t raw[CHUNK]; size_t n;
    i2s_read(I2S_PORT, raw, sizeof(raw), &n, portMAX_DELAY);
    for (int i = 0; i < CHUNK; i++) {
      // raw[i] is 32-bit I2S word; the 24-bit audio sits in bits [31:8].
      // Shifting right by 16 gives the top 16 bits = standard int16 audio.
      audioCombined[PRE_AUDIO + c * CHUNK + i] = (int16_t)(raw[i] >> 16);
    }
    // One piezo sample per chunk = 1000 chunks × 0.5 ms = 2 kHz
    piezo1Combined[PRE_PIEZO + c] = (uint16_t)analogRead(PIEZO1_PIN);
    piezo2Combined[PRE_PIEZO + c] = (uint16_t)analogRead(PIEZO2_PIN);
  }

  // ④ Compute peaks across the full window for the metadata line
  int pkA = 0;
  for (int i = 0; i < N_AUDIO; i++) {
    int a = audioCombined[i]; if (a < 0) a = -a;
    if (a > pkA) pkA = a;
  }
  int pk1 = 0, pk2 = 0;
  for (int i = 0; i < N_PIEZO; i++) {
    if (piezo1Combined[i] > pk1) pk1 = piezo1Combined[i];
    if (piezo2Combined[i] > pk2) pk2 = piezo2Combined[i];
  }

  // ⑤ Stream the event to the laptop
  Serial.println("#EVT");
  Serial.print("#META sr_audio=");     Serial.print(AUDIO_SR);
  Serial.print(" sr_piezo=");          Serial.print(PIEZO_SR);
  Serial.print(" n_audio=");           Serial.print(N_AUDIO);
  Serial.print(" n_piezo=");           Serial.print(N_PIEZO);
  Serial.print(" trigger_audio=");     Serial.print(PRE_AUDIO);   // always 8000
  Serial.print(" trigger_piezo=");     Serial.print(PRE_PIEZO);   // always 1000
  Serial.print(" peak_audio=");        Serial.print(pkA);
  Serial.print(" peak_p1=");           Serial.print(pk1);
  Serial.print(" peak_p2=");           Serial.print(pk2);
  Serial.print(" trig=");              Serial.println(trig);

  Serial.println("#A");
  for (int i = 0; i < N_AUDIO;  i++) Serial.println(audioCombined[i]);
  Serial.println("#P1");
  for (int i = 0; i < N_PIEZO;  i++) Serial.println(piezo1Combined[i]);
  Serial.println("#P2");
  for (int i = 0; i < N_PIEZO;  i++) Serial.println(piezo2Combined[i]);
  Serial.println("#EOE");
}

// ——————————————————————— MAIN LOOP ———————————————————————————————
unsigned long lastPiezoUs = 0;
int lastP1 = 0, lastP2 = 0;

void setup() {
  Serial.begin(500000);
  delay(300);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  i2sInit();
  Serial.println("#READY centered_collector v1 -- wait ~1 s before first shot");
}

void loop() {

  // ——— (A) Manual trigger from laptop ('T' or 't') ——————————————
  if (Serial.available()) {
    char c = Serial.read();
    if ((c == 'T' || c == 't') && preAudioCount == PRE_AUDIO) {
      captureAndSend("manual");
      delay(COOLDOWN_MS); resetPreBuffers(); return;
    }
  }

  // ——— (B) Drain I2S into the audio pre-trigger ring buffer ————
  // Non-blocking: returns whatever DMA has, or 0 bytes if empty.
  int32_t chunk[CHUNK]; size_t n;
  i2s_read(I2S_PORT, chunk, sizeof(chunk), &n, 0);
  int got = (int)(n / sizeof(int32_t));
  for (int i = 0; i < got; i++) {
    preAudio[preAudioHead] = (int16_t)(chunk[i] >> 16);
    preAudioHead = (preAudioHead + 1) % PRE_AUDIO;
    if (preAudioCount < PRE_AUDIO) preAudioCount++;

    // Audio trigger — only fires once the ring buffer is fully populated
    // (guarantees every capture has 0.5 s of real pre-trigger audio)
    if (preAudioCount == PRE_AUDIO) {
      long a = chunk[i] >> 8; if (a < 0) a = -a;
      if (a > AUDIO_THRESHOLD) {
        captureAndSend("audio");
        delay(COOLDOWN_MS); resetPreBuffers(); return;
      }
    }
  }

  // ——— (C) Piezo sampling at 2 kHz (every 500 µs) ——————————————
  unsigned long now = micros();
  if (now - lastPiezoUs >= 500) {
    lastPiezoUs = now;
    lastP1 = analogRead(PIEZO1_PIN);
    lastP2 = analogRead(PIEZO2_PIN);

    prePiezo1[prePiezoHead] = (uint16_t)lastP1;
    prePiezo2[prePiezoHead] = (uint16_t)lastP2;
    prePiezoHead = (prePiezoHead + 1) % PRE_PIEZO;
    if (prePiezoCount < PRE_PIEZO) prePiezoCount++;

    // Piezo trigger — same ring-buffer-full guard
    if (preAudioCount == PRE_AUDIO) {
      if (lastP1 > PIEZO1_THRESHOLD || lastP2 > PIEZO2_THRESHOLD) {
        const char* trig = (lastP1 >= lastP2) ? "piezo1" : "piezo2";
        captureAndSend(trig);
        delay(COOLDOWN_MS); resetPreBuffers(); return;
      }
    }
  }
}
