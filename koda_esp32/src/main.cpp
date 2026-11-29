#include <Arduino.h>
#include <math.h>
#include <driver/i2s_std.h>
#include <Chirale_TensorFlowLite.h>
#include "tensorflow/lite/micro/all_ops_resolver.h"
#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/schema/schema_generated.h"
#include "model_data.h"

// ---- TinyML Setup (Input: [1, 49, 10, 1] int8, Output: [1, 12] int8) ----
constexpr int kTensorArenaSize = 32 * 1024;
alignas(16) uint8_t tensor_arena[kTensorArenaSize];
const tflite::Model* tfl_model = nullptr;
tflite::MicroInterpreter* interpreter = nullptr;
TfLiteTensor* model_input = nullptr;
TfLiteTensor* model_output = nullptr;

// ترتيب الكلاسات الـ 12 (لازم يطابق CLASSES في train_koda_kws.py بالظبط)
const char* kLabels[12] = {
    "silence", "unknown", "cut_gas", "cut_power",
    "restore", "status", "yes", "no",
    "stop", "go", "on", "off"
};

// أمان الأوامر الصوتية: لازم احتمال الكلاس >= 80% وفاصل 1.5 ثانية بين الأوامر
constexpr float kMinVoiceProb = 0.80f;
constexpr unsigned long kVoiceCooldownMs = 1500;
unsigned long last_voice_cmd_ms = 0;

// ---- INMP441 I2S ----
constexpr gpio_num_t kI2sBclkPin = GPIO_NUM_4;
constexpr gpio_num_t kI2sWsPin   = GPIO_NUM_5;
constexpr gpio_num_t kI2sDataPin = GPIO_NUM_6;
constexpr uint32_t kSampleRateHz      = 16000;
constexpr size_t   kAudioWindowSamples = 16000; // 1 ثانية عند 16kHz
i2s_chan_handle_t rx_chan = nullptr;
bool i2s_ready = false;
int16_t audio_ring[kAudioWindowSamples];
size_t audio_write_idx = 0; // أول خانة هتتكتب = أقدم عينة في الـ ring

// ---- MFCC (matches tf.signal in train_koda_kws.py: 480-sample Hann, 320 step, 512-pt FFT, 20 mel 80-7600 Hz, 10 coeffs) ----
constexpr int kMfccFrames = 49;
constexpr int kMfccCoeffs = 10;
constexpr int kFrameLen   = 480;
constexpr int kFrameStep  = 320;
constexpr int kFftLen     = 512;
constexpr int kFftBins    = kFftLen / 2 + 1; // 257
constexpr int kNumMelBins = 20;
constexpr float kPi       = 3.14159265358979323846f;

static float hann_win[kFrameLen];
static float mel_w[kNumMelBins][kFftBins];
static float dct_m[kMfccCoeffs][kNumMelBins];
static float tw_cos[kFftLen / 2];
static float tw_sin[kFftLen / 2];
static bool  mfcc_tables_ready = false;

static float hzToMelHtk(float hz) { return 1127.0f * logf(1.0f + hz / 700.0f); }

void initMfccTables() {
    for (int n = 0; n < kFrameLen; ++n)
        hann_win[n] = 0.5f - 0.5f * cosf(2.0f * kPi * n / (float)kFrameLen); // periodic Hann (TF default)
    for (int i = 0; i < kFftLen / 2; ++i) {
        tw_cos[i] = cosf(2.0f * kPi * i / (float)kFftLen);
        tw_sin[i] = -sinf(2.0f * kPi * i / (float)kFftLen);
    }
    const float mel_lo = hzToMelHtk(80.0f);
    const float mel_hi = hzToMelHtk(7600.0f);
    float edges[kNumMelBins + 2];
    for (int i = 0; i < kNumMelBins + 2; ++i)
        edges[i] = mel_lo + (mel_hi - mel_lo) * i / (float)(kNumMelBins + 1);
    for (int m = 0; m < kNumMelBins; ++m) {
        for (int k = 0; k < kFftBins; ++k) {
            float w = 0.0f;
            if (k >= 1) { // TF zeroes the DC bin
                float f  = (8000.0f * k) / (float)(kFftBins - 1);
                float bm = hzToMelHtk(f);
                float ls = (bm - edges[m]) / (edges[m + 1] - edges[m]);
                float us = (edges[m + 2] - bm) / (edges[m + 2] - edges[m + 1]);
                w = fminf(ls, us);
                if (w < 0.0f) w = 0.0f;
            }
            mel_w[m][k] = w;
        }
    }
    // TF: dct2 (unnormalised, = 2*sum) times rsqrt(2*num_mel_bins)
    const float scale = 2.0f / sqrtf(2.0f * kNumMelBins);
    for (int c = 0; c < kMfccCoeffs; ++c)
        for (int m = 0; m < kNumMelBins; ++m)
            dct_m[c][m] = scale * cosf(kPi * c * (2.0f * m + 1.0f) / (2.0f * kNumMelBins));
    mfcc_tables_ready = true;
}

static void fft512(float *re, float *im) {
    // bit reversal
    for (int i = 1, j = 0; i < kFftLen; ++i) {
        int bit = kFftLen >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { float t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
    }
    for (int len = 2; len <= kFftLen; len <<= 1) {
        int half = len >> 1, step = kFftLen / len;
        for (int i = 0; i < kFftLen; i += len) {
            for (int k = 0; k < half; ++k) {
                float wr = tw_cos[k * step], wi = tw_sin[k * step];
                float xr = re[i + k + half] * wr - im[i + k + half] * wi;
                float xi = re[i + k + half] * wi + im[i + k + half] * wr;
                re[i + k + half] = re[i + k] - xr; im[i + k + half] = im[i + k] - xi;
                re[i + k] += xr;                   im[i + k] += xi;
            }
        }
    }
}

// ring[] holds 16000 samples; ring_start is the index of the OLDEST sample.
void computeMfcc(const int16_t *ring, size_t ring_len, size_t ring_start, float out_mfcc[kMfccFrames * kMfccCoeffs]) {
    if (!mfcc_tables_ready) initMfccTables();
    static float re[kFftLen], im[kFftLen], mag[kFftBins];
    for (int f = 0; f < kMfccFrames; ++f) {
        size_t base = (size_t)f * kFrameStep;
        for (int n = 0; n < kFftLen; ++n) {
            if (n < kFrameLen) {
                size_t idx = (ring_start + base + (size_t)n) % ring_len;
                re[n] = ((float)ring[idx] / 32768.0f) * hann_win[n];
            } else {
                re[n] = 0.0f;
            }
            im[n] = 0.0f;
        }
        fft512(re, im);
        for (int k = 0; k < kFftBins; ++k) mag[k] = sqrtf(re[k] * re[k] + im[k] * im[k]);
        float log_mel[kNumMelBins];
        for (int m = 0; m < kNumMelBins; ++m) {
            float e = 0.0f;
            for (int k = 0; k < kFftBins; ++k) e += mag[k] * mel_w[m][k];
            log_mel[m] = logf(e + 1e-6f);
        }
        for (int c = 0; c < kMfccCoeffs; ++c) {
            float v = 0.0f;
            for (int m = 0; m < kNumMelBins; ++m) v += log_mel[m] * dct_m[c][m];
            out_mfcc[f * kMfccCoeffs + c] = v;
        }
    }
}

// ---- UART Protocol State ----
uint8_t next_seq = 1;
bool pending_active = false;
uint8_t pending_seq = 0;
char pending_type[16] = "";
char pending_payload[24] = "";
unsigned long last_send_ms = 0;
uint8_t retry_count = 0;
unsigned long last_hb_tx_ms = 0;
unsigned long last_hb_rx_ms = 0;
bool link_was_ok = false;
char rx_buf[160];
size_t rx_len = 0;

constexpr unsigned long kRetryMs = 200;   // مطابق للـ spec
constexpr uint8_t kMaxRetries = 2;        // 1 إرسال + 2 إعادة = 3 محاولات إجمالاً

uint8_t crc8(const char *s, size_t n) {
    uint8_t c = 0;
    for (size_t i = 0; i < n; ++i) {
        c ^= (uint8_t)s[i];
        for (int b = 0; b < 8; ++b)
            c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
    }
    return c;
}

void transmitFrame(uint8_t seq, const char *type, const char *payload) {
    char body[48];
    snprintf(body, sizeof(body), "%u,%s,%s", seq, type, payload);
    uint8_t c = crc8(body, strlen(body));
    char frame[64];
    snprintf(frame, sizeof(frame), "$%s*%02X\n", body, c);
    Serial.print(frame);
}

void sendKodaCommand(const char *type, const char *payload) {
    pending_seq = next_seq++;
    if (next_seq == 0) next_seq = 1;
    strncpy(pending_type, type, sizeof(pending_type) - 1);
    pending_type[sizeof(pending_type) - 1] = '\0';
    strncpy(pending_payload, payload, sizeof(pending_payload) - 1);
    pending_payload[sizeof(pending_payload) - 1] = '\0';
    pending_active = true;
    retry_count = 0;
    last_send_ms = millis();
    transmitFrame(pending_seq, pending_type, pending_payload);
    Serial.printf("[KODA TX] %s %s (seq %u)\n", pending_type, pending_payload, pending_seq);
}

int8_t quantizeFloatToInputInt8(float value) {
    if (!model_input) return 0;
    float scale = model_input->params.scale;
    int32_t zp = model_input->params.zero_point;
    if (scale <= 0.0f) {
        int32_t v = (int32_t)lroundf(value);
        if (v < -128) v = -128;
        if (v > 127) v = 127;
        return (int8_t)v;
    }
    int32_t q = (int32_t)lroundf(value / scale) + zp;
    if (q < -128) q = -128;
    if (q > 127) q = 127;
    return (int8_t)q;
}

void dispatchVoiceIntent(int class_id, float prob) {
    const char* label = (class_id >= 0 && class_id < 12) ? kLabels[class_id] : "unknown";
    if (strcmp(label, "silence") == 0 || strcmp(label, "unknown") == 0) {
        Serial.printf("[TINYML] Ignored label: %s (p=%.2f)\n", label, prob);
        return;
    }
    if (prob < kMinVoiceProb) {
        Serial.printf("[TINYML] Low confidence for %s: p=%.2f < %.2f\n", label, prob, kMinVoiceProb);
        return;
    }
    unsigned long now = millis();
    if (last_voice_cmd_ms > 0 && (now - last_voice_cmd_ms < kVoiceCooldownMs)) {
        Serial.printf("[TINYML] Cooldown active, skipped %s\n", label);
        return;
    }
    last_voice_cmd_ms = now;
    Serial.printf("[TINYML] Voice Command: %s (class=%d, p=%.2f)\n", label, class_id, prob);
    if (strcmp(label, "cut_gas") == 0 || strcmp(label, "stop") == 0) {
        sendKodaCommand("CMD", "CUT_GAS");
    } else if (strcmp(label, "cut_power") == 0 || strcmp(label, "off") == 0) {
        sendKodaCommand("CMD", "CUT_PWR");
    } else if (strcmp(label, "restore") == 0 || strcmp(label, "on") == 0) {
        sendKodaCommand("CMD", "RESTORE");
    } else if (strcmp(label, "status") == 0) {
        sendKodaCommand("STATUS", "ALL");
    } else {
        Serial.printf("[TINYML] Unmapped keyword: %s\n", label);
    }
}

void runVoiceInferenceFromInt8(const int8_t spectrogram_49x10[490], bool trigger_command) {
    if (!interpreter || !model_input || !model_output) {
        Serial.println("[TINYML] Not initialized!");
        return;
    }
    memcpy(model_input->data.int8, spectrogram_49x10, 490);
    unsigned long t0 = micros();
    TfLiteStatus status = interpreter->Invoke();
    unsigned long elapsed_us = micros() - t0;
    if (status != kTfLiteOk) {
        Serial.println("[TINYML] Invoke failed!");
        return;
    }
    int best_idx = 0;
    int8_t best_val = model_output->data.int8[0];
    for (int i = 1; i < 12; ++i) {
        if (model_output->data.int8[i] > best_val) {
            best_val = model_output->data.int8[i];
            best_idx = i;
        }
    }
    // الاحتمال الحقيقي من معاملات تكميم المخرج
    float prob = ((float)best_val - (float)model_output->params.zero_point) * model_output->params.scale;
    Serial.printf("[TINYML] Inference done in %lu us -> top class=%d (%s), p=%.2f\n",
                  elapsed_us, best_idx, kLabels[best_idx], prob);
    if (trigger_command) {
        dispatchVoiceIntent(best_idx, prob);
    }
}

void runVoiceInferenceFromFloat(const float mfcc_49x10[490], bool trigger_command) {
    if (!model_input) return;
    int8_t quantized[490];
    for (int i = 0; i < 490; ++i) {
        quantized[i] = quantizeFloatToInputInt8(mfcc_49x10[i]);
    }
    runVoiceInferenceFromInt8(quantized, trigger_command);
}

void initTinyML() {
    tfl_model = tflite::GetModel(g_koda_model_data);
    if (tfl_model->version() != TFLITE_SCHEMA_VERSION) {
        Serial.println("[TINYML] Model schema version mismatch!");
        return;
    }
    static tflite::AllOpsResolver resolver;
    static tflite::MicroInterpreter static_interpreter(
        tfl_model, resolver, tensor_arena, kTensorArenaSize);
    interpreter = &static_interpreter;
    if (interpreter->AllocateTensors() != kTfLiteOk) {
        Serial.println("[TINYML] AllocateTensors() failed!");
        interpreter = nullptr;
        return;
    }
    model_input = interpreter->input(0);
    model_output = interpreter->output(0);
    if (model_output->dims->data[1] != 12) {
        Serial.printf("[TINYML] Model has %d outputs, expected 12. Check CLASSES in train_koda_kws.py\n",
                      model_output->dims->data[1]);
        interpreter = nullptr;
        return;
    }
    Serial.printf("[TINYML] Ready | Model=%u bytes | Arena=%u/%d | Scale=%.6f ZP=%ld\n",
                  g_koda_model_len,
                  (unsigned)interpreter->arena_used_bytes(),
                  kTensorArenaSize,
                  model_input->params.scale,
                  (long)model_input->params.zero_point);
}

// ---- INMP441 I2S Setup & Polling ----
bool initInmp441I2s() {
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
    if (i2s_new_channel(&chan_cfg, nullptr, &rx_chan) != ESP_OK) {
        Serial.println("[I2S] Failed to create RX channel");
        return false;
    }
    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(kSampleRateHz),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = kI2sBclkPin,
            .ws   = kI2sWsPin,
            .dout = I2S_GPIO_UNUSED,
            .din  = kI2sDataPin,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv   = false,
            },
        },
    };
    std_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;
    if (i2s_channel_init_std_mode(rx_chan, &std_cfg) != ESP_OK) {
        Serial.println("[I2S] Failed to init STD mode");
        return false;
    }
    if (i2s_channel_enable(rx_chan) != ESP_OK) {
        Serial.println("[I2S] Failed to enable RX channel");
        return false;
    }
    i2s_ready = true;
    Serial.println("[I2S] INMP441 ready at 16kHz");
    return true;
}

void pollInmp441Audio() {
    if (!i2s_ready || !rx_chan) return;
    int32_t raw_samples[128];
    size_t bytes_read = 0;
    if (i2s_channel_read(rx_chan, raw_samples, sizeof(raw_samples), &bytes_read, 0) == ESP_OK && bytes_read > 0) {
        size_t count = bytes_read / sizeof(int32_t);
        for (size_t i = 0; i < count; ++i) {
            // INMP441: عينة 24-bit في أعلى إطار 32-bit. >>16 بيدّي int16 بنفس مقياس ملفات WAV بتاعة التدريب.
            int16_t s16 = (int16_t)(raw_samples[i] >> 16);
            audio_ring[audio_write_idx] = s16;
            audio_write_idx = (audio_write_idx + 1) % kAudioWindowSamples;
        }
    }
}

void handleLine(char *line) {
    while (*line == ' ' || *line == '\t') line++;
    size_t len = strlen(line);
    while (len > 0 && (line[len - 1] == ' ' || line[len - 1] == '\t')) {
        line[--len] = '\0';
    }
    if (len == 0) return;
    if (line[0] == '$') {
        char *star = strrchr(line, '*');
        if (!star || strlen(star) != 3) return;
        uint8_t rx_crc = (uint8_t)strtoul(star + 1, nullptr, 16);
        size_t body_len = (size_t)(star - (line + 1));
        if (crc8(line + 1, body_len) != rx_crc) return;
        *star = '\0';
        char *body = line + 1;
        char *c1 = strchr(body, ',');
        if (!c1) return;
        *c1 = '\0';
        char *type = c1 + 1;
        char *c2 = strchr(type, ',');
        if (!c2) return;
        *c2 = '\0';
        char *payload = c2 + 1;
        uint8_t seq = (uint8_t)atoi(body);
        if (strcmp(type, "HB") == 0) {
            last_hb_rx_ms = millis();
            return;
        }
        if (pending_active && seq == pending_seq) {
            pending_active = false;
            Serial.printf("[KODA] %s %s (seq %u)\n", type, payload, seq);
        }
        return;
    }
    if (strncmp(line, "ALERT:", 6) == 0) { Serial.printf("[PICO ALERT] %s\n", line); return; }
    if (strncmp(line, "WARN:", 5) == 0)  { Serial.printf("[PICO WARN] %s\n", line); return; }
    if (strncmp(line, "SAFE|", 5) == 0 || line[0] == '[') return;
    for (size_t i = 0; line[i]; ++i) line[i] = toupper((unsigned char)line[i]);
    if (strcmp(line, "CUT_GAS") == 0 || strcmp(line, "1") == 0) {
        sendKodaCommand("CMD", "CUT_GAS");
    } else if (strcmp(line, "CUT_PWR") == 0 || strcmp(line, "2") == 0) {
        sendKodaCommand("CMD", "CUT_PWR");
    } else if (strcmp(line, "RESTORE") == 0 || strcmp(line, "3") == 0) {
        sendKodaCommand("CMD", "RESTORE");
    } else if (strcmp(line, "STATUS") == 0 || strcmp(line, "4") == 0) {
        sendKodaCommand("STATUS", "ALL");
    } else if (strcmp(line, "TEST_ML") == 0 || strcmp(line, "5") == 0) {
        static int8_t dummy_mfcc[490];
        for (int i = 0; i < 490; ++i) dummy_mfcc[i] = (int8_t)((i % 64) - 32);
        runVoiceInferenceFromInt8(dummy_mfcc, false);
    } else if (strcmp(line, "TEST_VOICE") == 0 || strcmp(line, "6") == 0) {
        static float dummy_float_mfcc[490];
        for (int i = 0; i < 490; ++i) dummy_float_mfcc[i] = ((i % 20) - 10) * 0.1f;
        runVoiceInferenceFromFloat(dummy_float_mfcc, true);
    } else if (strcmp(line, "TEST_MIC") == 0 || strcmp(line, "7") == 0) {
        static float live_mfcc[490];
        unsigned long t0 = micros();
        computeMfcc(audio_ring, kAudioWindowSamples, audio_write_idx, live_mfcc);
        Serial.printf("[MFCC] computed in %lu us\n", micros() - t0);
        runVoiceInferenceFromFloat(live_mfcc, true);
    } else {
        Serial.println("Commands: [1] CUT_GAS | [2] CUT_PWR | [3] RESTORE | [4] STATUS | [5] TEST_ML | [6] TEST_VOICE | [7] TEST_MIC");
    }
}

void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n[KODA ESP32-S3] Booting...");
    initTinyML();
    Serial.println("Commands: [1] CUT_GAS | [2] CUT_PWR | [3] RESTORE | [4] STATUS | [5] TEST_ML | [6] TEST_VOICE | [7] TEST_MIC");
    initMfccTables();
    initInmp441I2s();
}

void loop() {
    unsigned long now = millis();
    pollInmp441Audio();
    if (now - last_hb_tx_ms >= 1000) {
        last_hb_tx_ms = now;
        Serial.print("$0,HB,*12\n");
        bool link_ok = (last_hb_rx_ms > 0) && (now - last_hb_rx_ms < 4000);
        if (link_ok != link_was_ok) {
            link_was_ok = link_ok;
            Serial.println(link_ok ? "[KODA] Link OK" : "[KODA] Link LOST");
        }
    }
    if (pending_active && (now - last_send_ms >= kRetryMs)) {
        if (retry_count < kMaxRetries) {
            retry_count++;
            last_send_ms = now;
            transmitFrame(pending_seq, pending_type, pending_payload);
        } else {
            pending_active = false;
            Serial.printf("[KODA] TIMEOUT waiting for seq %u\n", pending_seq);
        }
    }
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
            if (rx_len > 0) {
                rx_buf[rx_len] = '\0';
                handleLine(rx_buf);
                rx_len = 0;
            }
        } else if (rx_len < sizeof(rx_buf) - 1) {
            rx_buf[rx_len++] = c;
        }
    }
}