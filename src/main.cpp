#include <Arduino.h>
/*
 * NILA - A2DP sink + Hands-Free client (two-way SCO audio over HCI)
 *
 *   Phone music   -> A2DP -> built-in DAC -> PAM8406
 *   Call audio    -> SCO (HCI) -> hf_incoming_cb -> built-in DAC -> PAM8406
 *   MAX4466 (GPIO34) -> hf_outgoing_cb -> SCO (HCI) -> phone
 *
 * REQUIREMENTS (checked at compile time below):
 *   - Bluetooth HFP Client enabled in the SDK
 *   - HFP audio data path = HCI   (NOT PCM)
 *   - Controller SCO data path = HCI
 * With ESP-IDF (menuconfig):
 *   Component config -> Bluetooth -> Bluedroid -> [*] Hands Free/Handset Profile
 *       -> [*] Hands Free Profile Client, Audio(SCO) data path = HCI
 *   Component config -> Bluetooth -> Bluetooth controller -> BR/EDR SCO data path = HCI
 * Do NOT define dummy functions to silence linker errors: the SCO audio will not flow.
 *
 * Serial commands (115200): a = connect audio (SCO)   d = disconnect audio
 *                           y = answer call            n = hang up / reject
 *                           v = start voice recognition (phone assistant)
 */
#include "sdkconfig.h"

// ---- compile-time sanity checks (clear message instead of a confusing link error) ----
#if !defined(CONFIG_BT_HFP_ENABLE) && !defined(CONFIG_HFP_ENABLE)
  #error "HFP is not enabled in this SDK build. Enable Hands Free Profile (HFP) Client."
#endif
#if defined(CONFIG_BT_HFP_AUDIO_DATA_PATH_PCM) || defined(CONFIG_HFP_AUDIO_DATA_PATH_PCM)
  #error "HFP audio path is PCM. Set Audio(SCO) data path to HCI, otherwise no audio reaches the ESP32."
#endif

#include "BluetoothA2DPSink.h"
#include "esp_bt.h"
#include "esp_gap_bt_api.h"
#include "esp_hf_client_api.h"
#include "driver/i2s.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/ringbuf.h"

BluetoothA2DPSink a2dp_sink;

/* ---------------- settings ---------------- */
#define MIC_PIN         34      // MAX4466 OUT (ADC1, input only)
#define MIC_GAIN_SHIFT  4       // 12-bit ADC -> 16-bit PCM. Lower it if the voice clips
#define TOUCH_ANSWER_PIN  32    // touch = answer, hold 1.5 s = open call audio
#define TOUCH_HANGUP_PIN  33    // touch = hang up, hold 1.5 s = close call audio
#define TOUCH_PERCENT     70
#define MUSIC_RATE      44100
#define SCO_RATE        8000    // CVSD. (mSBC 16 kHz is not handled here: leave WBS disabled)
/* ------------------------------------------ */

static RingbufHandle_t    s_rb;          // stereo 16-bit PCM for the DAC
static RingbufHandle_t    s_mic_rb;      // mono 16-bit PCM from the mic
static esp_timer_handle_t s_mic_timer = NULL;
static volatile bool      s_sco_open = false;
static volatile bool      s_hf_slc   = false;
static volatile bool      s_incoming = false;
static esp_bd_addr_t      s_peer;
static int32_t            s_dc = 2048 * 256;

static void rb_flush(RingbufHandle_t rb) {
  size_t n; void *p;
  while ((p = xRingbufferReceive(rb, &n, 0)) != NULL) vRingbufferReturnItem(rb, p);
}

/* ---------- DAC output task ---------- */
static void dac_out_task(void *arg) {
  for (;;) {
    size_t sz = 0;
    uint8_t *d = (uint8_t *)xRingbufferReceiveUpTo(s_rb, &sz, pdMS_TO_TICKS(100), 512);
    if (d) {
      uint16_t *s = (uint16_t *)d;
      for (size_t i = 0; i < sz / 2; i++) s[i] ^= 0x8000;   // signed -> unsigned for the built-in DAC
      size_t w = 0;
      i2s_write(I2S_NUM_0, d, sz, &w, portMAX_DELAY);
      vRingbufferReturnItem(s_rb, d);
    }
  }
}

/* ---------- microphone sampling ---------- */
static void mic_timer_cb(void *arg) {
  int raw = analogRead(MIC_PIN);                            // 0..4095, biased at ~Vcc/2
  s_dc += (raw * 256 - s_dc) >> 9;                          // slow DC removal
  int32_t v = (raw - (s_dc >> 8)) << MIC_GAIN_SHIFT;
  if (v > 32767) v = 32767; else if (v < -32768) v = -32768;
  int16_t s = (int16_t)v;
  xRingbufferSend(s_mic_rb, &s, sizeof(s), 0);
}

static void mic_start(uint32_t rate) {
  if (!s_mic_timer) {
    esp_timer_create_args_t a;
    memset(&a, 0, sizeof(a));
    a.callback = mic_timer_cb;
    a.name = "mic";
    esp_timer_create(&a, &s_mic_timer);
  }
  rb_flush(s_mic_rb);
  esp_timer_start_periodic(s_mic_timer, 1000000 / rate);
}

static void mic_stop() {
  if (s_mic_timer) esp_timer_stop(s_mic_timer);
  rb_flush(s_mic_rb);
}

static void audio_route(bool call_audio, uint32_t rate) {
  s_sco_open = call_audio;
  rb_flush(s_rb);
  i2s_zero_dma_buffer(I2S_NUM_0);
  i2s_set_clk(I2S_NUM_0, rate, I2S_BITS_PER_SAMPLE_16BIT, I2S_CHANNEL_STEREO);
  if (call_audio) mic_start(rate); else mic_stop();
  Serial.print("AUDIO -> "); Serial.print(call_audio ? "CALL " : "MUSIC "); Serial.println(rate);
}

/* ---------- SCO data callbacks (run in the Bluetooth task: keep them light) ---------- */
// phone -> ESP32: mono PCM, duplicate to stereo for the DAC
static void hf_incoming_cb(const uint8_t *buf, uint32_t len) {
  const int16_t *in = (const int16_t *)buf;
  uint32_t n = len / 2;
  int16_t tmp[256];
  while (n) {
    uint32_t c = n > 128 ? 128 : n;
    for (uint32_t i = 0; i < c; i++) { tmp[2 * i] = in[i]; tmp[2 * i + 1] = in[i]; }
    xRingbufferSend(s_rb, tmp, c * 4, 0);
    in += c; n -= c;
  }
  // Over HCI the stack only asks for the next outgoing packet after this call.
  // Without it the phone never receives the microphone.
  esp_hf_client_outgoing_data_ready();
}

// ESP32 -> phone: fill exactly 'sz' bytes (pad with silence if the mic is behind)
static uint32_t hf_outgoing_cb(uint8_t *buf, uint32_t sz) {
  uint32_t have = 0;
  while (have < sz) {
    size_t got = 0;
    void *p = xRingbufferReceiveUpTo(s_mic_rb, &got, 0, sz - have);
    if (!p) break;
    memcpy(buf + have, p, got);
    vRingbufferReturnItem(s_mic_rb, p);
    have += got;
  }
  if (have < sz) memset(buf + have, 0, sz - have);
  return sz;
}

/* ---------- HFP events ---------- */
static void hf_cb(esp_hf_client_cb_event_t event, esp_hf_client_cb_param_t *p) {
    Serial.print("HF EVT: "); Serial.println((int)event);
  switch (event) {
    case ESP_HF_CLIENT_CONNECTION_STATE_EVT:
      s_hf_slc = (p->conn_stat.state == ESP_HF_CLIENT_CONNECTION_STATE_SLC_CONNECTED);
      if (s_hf_slc) memcpy(s_peer, p->conn_stat.remote_bda, sizeof(esp_bd_addr_t));
      Serial.print("HFP state: "); Serial.println((int)p->conn_stat.state);
      break;

    case ESP_HF_CLIENT_AUDIO_STATE_EVT:
      Serial.print("SCO state: "); Serial.println((int)p->audio_stat.state);
      if (p->audio_stat.state == ESP_HF_CLIENT_AUDIO_STATE_CONNECTED)
        audio_route(true, SCO_RATE);
      else if (p->audio_stat.state == ESP_HF_CLIENT_AUDIO_STATE_DISCONNECTED)
        audio_route(false, MUSIC_RATE);
      break;

    case ESP_HF_CLIENT_CIND_CALL_EVT:                      // a call became active: open SCO if the phone did not
      Serial.print("CALL status: "); Serial.println((int)p->call.status);
      if (p->call.status == ESP_HF_CALL_STATUS_CALL_IN_PROGRESS && s_hf_slc && !s_sco_open)
        esp_hf_client_connect_audio(s_peer);
      break;

    case ESP_HF_CLIENT_CIND_CALL_SETUP_EVT:
      s_incoming = (p->call_setup.status == ESP_HF_CALL_SETUP_STATUS_INCOMING);
      Serial.print("CALL setup: "); Serial.println((int)p->call_setup.status);
      break;

    default:
      break;
  }
}

/* ---------- touch pads ---------- */
struct Pad { int pin; int base; int cnt; bool down; uint32_t t0; };

static int touch_avg(int pin) {
  int sum = 0;
  for (int i = 0; i < 16; i++) { sum += touchRead(pin); vTaskDelay(pdMS_TO_TICKS(5)); }
  return sum / 16;
}

static bool pad_event(Pad &p, uint32_t &held) {
  bool touched = touchRead(p.pin) < (p.base * TOUCH_PERCENT / 100);
  if (touched) { if (p.cnt < 6) p.cnt++; } else if (p.cnt > 0) p.cnt--;
  if (!p.down && p.cnt >= 4) { p.down = true; p.t0 = millis(); }
  else if (p.down && p.cnt == 0) { p.down = false; held = millis() - p.t0; return true; }
  return false;
}

static void do_answer(bool hold) {
  if (!s_hf_slc) return;
  if (hold) { if (!s_sco_open) esp_hf_client_connect_audio(s_peer); }
  else if (s_incoming) esp_hf_client_answer_call();
}
static void do_hangup(bool hold) {
  if (!s_hf_slc) return;
  if (hold) { if (s_sco_open) esp_hf_client_disconnect_audio(s_peer); }
  else esp_hf_client_reject_call();
}

static void touch_task(void *arg) {
  vTaskDelay(pdMS_TO_TICKS(1500));                         // do not touch the pads during boot
  Pad ans = { TOUCH_ANSWER_PIN, 0, 0, false, 0 };
  Pad hup = { TOUCH_HANGUP_PIN, 0, 0, false, 0 };
  ans.base = touch_avg(ans.pin);
  hup.base = touch_avg(hup.pin);
  Serial.print("TOUCH base answer="); Serial.print(ans.base);
  Serial.print(" hangup="); Serial.println(hup.base);
  for (;;) {
    uint32_t held = 0;
    if (pad_event(ans, held)) do_answer(held >= 1500);
    if (pad_event(hup, held)) do_hangup(held >= 1500);
    vTaskDelay(pdMS_TO_TICKS(30));
  }
}

static void handsfree_begin() {
  s_rb     = xRingbufferCreate(16 * 1024, RINGBUF_TYPE_BYTEBUF);
  s_mic_rb = xRingbufferCreate(4 * 1024,  RINGBUF_TYPE_BYTEBUF);
  analogReadResolution(12);
  xTaskCreate(dac_out_task, "dac_out", 3072, NULL, 5, NULL);
  xTaskCreate(touch_task,   "touch",   3072, NULL, 3, NULL);

  esp_hf_client_register_callback(hf_cb);
  esp_hf_client_init();
  esp_hf_client_register_data_callback(hf_incoming_cb, hf_outgoing_cb);
  Serial.println("HANDS-FREE READY");
}

/* ---------- setup / loop ---------- */
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println();
  Serial.println("========== NILA START ==========");

  i2s_config_t i2s_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX | I2S_MODE_DAC_BUILT_IN),
    .sample_rate = 44100,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = (i2s_comm_format_t)0,
    .intr_alloc_flags = 0,
    .dma_buf_count = 8,
    .dma_buf_len = 64,
    .use_apll = false
  };
  a2dp_sink.set_i2s_config(i2s_config);
  Serial.println("DAC AUDIO CONFIGURED");

  a2dp_sink.start("NILA");
  delay(1500);

  handsfree_begin();                                       // after the A2DP stack is up
  delay(300);

  esp_err_t result = esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
  if (result == ESP_OK) Serial.println("NILA IS DISCOVERABLE");
  else { Serial.print("GAP ERROR: "); Serial.println((int)result); }

  Serial.println("========== NILA READY ==========");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (!s_hf_slc && c != '\n' && c != '\r') { Serial.println("HFP not connected yet"); continue; }
    if      (c == 'a') esp_hf_client_connect_audio(s_peer);
    else if (c == 'd') esp_hf_client_disconnect_audio(s_peer);
    else if (c == 'y') esp_hf_client_answer_call();
    else if (c == 'n') esp_hf_client_reject_call();
    else if (c == 'v') esp_hf_client_start_voice_recognition();
  }
  delay(50);
}
