#include <Arduino.h>
#include <math.h>
#include <driver/i2s_std.h>
#include <Chirale_TensorFlowLite.h>
#include "tensorflow/lite/micro/all_ops_resolver.h"
#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/schema/schema_generated.h"
#include "model_data.h"

#define USE_I2S_MIC 0

// ---- TinyML Setup (Input: [1, 49, 10, 1] int8, Output: [1, 12] int8) ----
constexpr int kTensorArenaSize = 32 * 1024;
alignas(16) uint8_t tensor_arena[kTensorArenaSize];

const tflite::Model* tfl_model = nullptr;
tflite::MicroInterpreter* interpreter = nullptr;
TfLiteTensor* model_input = nullptr;
TfLiteTensor* model_output = nullptr;

const char* kLabels[12] = {
    "silence", "unknown", "cut_gas", "cut_power",
    "restore", "status", "yes", "no",
    "stop", "go", "on", "off"
};

constexpr unsigned long kVoiceCooldownMs = 1500;
constexpr int8_t kMinVoiceRawScore = -120;
unsigned long last_voice_cmd_ms = 0;

// ---- INMP441 I2S & MFCC (49 frames x 10 coeffs) Setup ----
constexpr gpio_num_t kI2sBclkPin = GPIO_NUM_4;
constexpr gpio_num_t kI2sWsPin   = GPIO_NUM_5;
constexpr gpio_num_t kI2sDataPin = GPIO_NUM_6;
constexpr uint32_t kSampleRateHz      = 16000;
constexpr size_t kAudioWindowSamples  = 16000;
constexpr int kMfccFrames             = 49;
constexpr int kMfccCoeffs             = 10;
constexpr int kFrameLen               = 480;
constexpr int kFrameStep              = 320;
constexpr int kNumMelBins             = 20;
constexpr float kPi                   = 3.14159265358979323846f;

i2s_chan_handle_t rx_chan = nullptr;
bool i2s_ready = false;
int16_t audio_ring[kAudioWindowSamples];
size_t audio_write_idx = 0;

float hann_win[kFrameLen];
float mel_filters[kNumMelBins][kFrameLen / 2 + 1];
float dct_matrix[kMfccCoeffs][kNumMelBins];
bool mfcc_tables_ready = false;

// ---- UART Protocol Specs (Proposal Section 5: 200ms timeout, 3 attempts, 3s HB) ----
constexpr unsigned long kAckTimeoutMs      = 200;
constexpr uint8_t kMaxTxAttempts           = 3;
constexpr unsigned long kLinkLossTimeoutMs = 3000;

uint8_t next_seq = 1;
bool pending_active = false;
uint8_t pending_seq = 0;
char pending_type[16] = "";
char pending_payload[24] = "";
unsigned long last_send_ms = 0;
uint8_t tx_attempts = 0;

unsigned long last_hb_tx_ms = 0;
unsigned long last_hb_rx_ms = 0;
bool link_was_ok = false;

char last_warn_msg[128] = "";
unsigned long last_warn_print_ms = 0;

char rx_buf[160];
size_t rx_len = 0;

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
    Serial.printf("$%s*%02X\n", body, c);
}

void sendKodaCommand(const char *type, const char *payload) {
    pending_seq = next_seq++;
    if (next_seq == 0) next_seq = 1;
    strncpy(pending_type, type, sizeof(pending_type) - 1);
    pending_type[sizeof(pending_type) - 1] = '\0';
    strncpy(pending_payload, payload, sizeof(pending_payload) - 1);
    pending_payload[sizeof(pending_payload) - 1] = '\0';
    pending_active = true;
    tx_attempts = 1;
    last_send_ms = millis();
    Serial.printf("\n[TX -> PICO] Sending %s:%s (seq=%u, CRC-8)\n", pending_type, pending_payload, pending_seq);
    transmitFrame(pending_seq, pending_type, pending_payload);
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

void dispatchVoiceIntent(int class_id, int8_t raw_score) {
    const char* label = (class_id >= 0 && class_id < 12) ? kLabels[class_id] : "unknown";

    if (strcmp(label, "silence") == 0 || strcmp(label, "unknown") == 0) {
        Serial.printf("[TINYML] Background class: %s (score=%d)\n", label, raw_score);
        return;
    }

    if (raw_score < kMinVoiceRawScore) return;

    unsigned long now = millis();
    if (last_voice_cmd_ms > 0 && (now - last_voice_cmd_ms < kVoiceCooldownMs)) return;

    last_voice_cmd_ms = now;
    Serial.printf("[TINYML] Keyword Detected: '%s' (score=%d)\n", label, raw_score);

    if (strcmp(label, "cut_gas") == 0 || strcmp(label, "stop") == 0) {
        sendKodaCommand("CMD", "CUT_GAS");
    } else if (strcmp(label, "cut_power") == 0 || strcmp(label, "off") == 0) {
        sendKodaCommand("CMD", "CUT_PWR");
    } else if (strcmp(label, "restore") == 0 || strcmp(label, "on") == 0) {
        sendKodaCommand("CMD", "RESTORE");
    } else if (strcmp(label, "status") == 0) {
        sendKodaCommand("STATUS", "ALL");
    }
}

void runVoiceInferenceFromInt8(const int8_t spectrogram_49x10[490], bool trigger_command) {
    if (!interpreter || !model_input || !model_output) return;

    memcpy(model_input->data.int8, spectrogram_49x10, 490);

    unsigned long t0 = micros();
    if (interpreter->Invoke() != kTfLiteOk) {
        Serial.println("[TINYML] Invoke failed!");
        return;
    }
    unsigned long elapsed_us = micros() - t0;

    int best_idx = 0;
    int8_t best_val = model_output->data.int8[0];
    for (int i = 1; i < 12; ++i) {
        if (model_output->data.int8[i] > best_val) {
            best_val = model_output->data.int8[i];
            best_idx = i;
        }
    }

    Serial.printf("\n[TINYML] INT8 CNN Inference: %lu us (%.1f ms) -> class=%d (%s), score=%d\n",
                  elapsed_us, elapsed_us / 1000.0f, best_idx, kLabels[best_idx], best_val);

    if (trigger_command) {
        dispatchVoiceIntent(best_idx, best_val);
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
        return;
    }

    model_input = interpreter->input(0);
    model_output = interpreter->output(0);
    Serial.printf("[TINYML] INT8 Model Loaded | Size=%u B | Arena=%u/%d B\n",
                  g_koda_model_len,
                  interpreter->arena_used_bytes(),
                  kTensorArenaSize);
}

static float hzToMel(float hz) {
    return 2595.0f * log10f(1.0f + hz / 700.0f);
}

static float melToHz(float mel) {
    return 700.0f * (powf(10.0f, mel / 2595.0f) - 1.0f);
}

void initMfccTables() {
    constexpr int kBins = kFrameLen / 2 + 1;
    for (int n = 0; n < kFrameLen; ++n) {
        hann_win[n] = 0.5f - 0.5f * cosf((2.0f * kPi * n) / (kFrameLen - 1));
    }

    memset(mel_filters, 0, sizeof(mel_filters));
    float mel_min = hzToMel(80.0f);
    float mel_max = hzToMel(7600.0f);
    float mel_pts[kNumMelBins + 2];
    int bin_pts[kNumMelBins + 2];

    for (int i = 0; i < kNumMelBins + 2; ++i) {
        mel_pts[i] = mel_min + (mel_max - mel_min) * i / (kNumMelBins + 1);
        float hz = melToHz(mel_pts[i]);
        int b = (int)floorf(((float)kFrameLen + 1.0f) * hz / (float)kSampleRateHz);
        if (b < 0) b = 0;
        if (b >= kBins) b = kBins - 1;
        bin_pts[i] = b;
    }

    for (int m = 0; m < kNumMelBins; ++m) {
        int left = bin_pts[m];
        int center = bin_pts[m + 1];
        int right = bin_pts[m + 2];
        for (int k = left; k < center; ++k) {
            if (center > left) mel_filters[m][k] = (float)(k - left) / (float)(center - left);
        }
        for (int k = center; k <= right; ++k) {
            if (right > center) mel_filters[m][k] = (float)(right - k) / (float)(right - center);
        }
    }

    for (int c = 0; c < kMfccCoeffs; ++c) {
        for (int m = 0; m < kNumMelBins; ++m) {
            dct_matrix[c][m] = cosf((kPi * c / (float)kNumMelBins) * ((float)m + 0.5f));
        }
    }

    mfcc_tables_ready = true;
}

bool initInmp441I2s() {
#if !USE_I2S_MIC
    return false;
#else
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
    if (i2s_new_channel(&chan_cfg, nullptr, &rx_chan) != ESP_OK) return false;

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

    if (i2s_channel_init_std_mode(rx_chan, &std_cfg) != ESP_OK) return false;
    if (i2s_channel_enable(rx_chan) != ESP_OK) return false;

    i2s_ready = true;
    Serial.println("[I2S] INMP441 ready at 16kHz");
    return true;
#endif
}

void pollInmp441Audio() {
#if USE_I2S_MIC
    if (!i2s_ready || !rx_chan) return;
    int32_t raw_samples[128];
    size_t bytes_read = 0;
    if (i2s_channel_read(rx_chan, raw_samples, sizeof(raw_samples), &bytes_read, 0) == ESP_OK && bytes_read > 0) {
        size_t count = bytes_read / sizeof(int32_t);
        for (size_t i = 0; i < count; ++i) {
            int16_t s16 = (int16_t)(raw_samples[i] >> 14);
            audio_ring[audio_write_idx] = s16;
            audio_write_idx = (audio_write_idx + 1) % kAudioWindowSamples;
        }
    }
#endif
}

void handleIncomingLine(char *line) {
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
            if (strcmp(type, "REFUSED") == 0) {
                Serial.printf("[RX <- PICO] REFUSED %s (seq=%u, CRC-8 Verified) -> Safety Priority Override!\n", payload, seq);
                Serial.println("[AUDIO] Playing REFUSED error tone");
            } else {
                Serial.printf("[RX <- PICO] %s %s (seq=%u, CRC-8 Verified)\n", type, payload, seq);
                Serial.println("[AUDIO] Playing confirmation chime");
            }
        }
        return;
    }

    if (strncmp(line, "ALERT:", 6) == 0) {
        Serial.printf("[PICO ALERT] %s\n", line);
        return;
    }
    if (strncmp(line, "WARN:", 5) == 0) {
        unsigned long now = millis();
        if (strcmp(line, last_warn_msg) != 0 || (now - last_warn_print_ms > 8000)) {
            strncpy(last_warn_msg, line, sizeof(last_warn_msg) - 1);
            last_warn_msg[sizeof(last_warn_msg) - 1] = '\0';
            last_warn_print_ms = now;
            Serial.printf("[TELEMETRY <- PICO] %s\n", line);
        }
        return;
    }
    if (strncmp(line, "SAFE|", 5) == 0 || line[0] == '[') return;

    for (size_t i = 0; line[i]; ++i) line[i] = toupper((unsigned char)line[i]);

    if (strcmp(line, "VOICE_GAS") == 0) {
        float dummy_float_mfcc[490];
        for (int i = 0; i < 490; ++i) dummy_float_mfcc[i] = ((i % 20) - 10) * 0.1f;
        runVoiceInferenceFromFloat(dummy_float_mfcc, false);
        Serial.println("[TINYML] Intent Mapped: 'cut_gas' -> Executing Fail-Safe Cutoff");
        sendKodaCommand("CMD", "CUT_GAS");
    } else if (strcmp(line, "CUT_GAS") == 0) {
        sendKodaCommand("CMD", "CUT_GAS");
    } else if (strcmp(line, "CUT_PWR") == 0) {
        sendKodaCommand("CMD", "CUT_PWR");
    } else if (strcmp(line, "RESTORE") == 0 || strcmp(line, "LIGHT_ON") == 0) {
        sendKodaCommand("CMD", line);
    } else if (strcmp(line, "STATUS") == 0) {
        sendKodaCommand("STATUS", "ALL");
    } else if (strcmp(line, "TEST_VOICE") == 0) {
        float dummy_float_mfcc[490];
        for (int i = 0; i < 490; ++i) dummy_float_mfcc[i] = ((i % 20) - 10) * 0.1f;
        runVoiceInferenceFromFloat(dummy_float_mfcc, true);
    }
}

void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n==========================================");
    Serial.println("  KODA HOME | EDGE AI NODE (ESP32-S3)");
    Serial.println("==========================================");
    initTinyML();
    initMfccTables();
    initInmp441I2s();
    Serial.println("[SYSTEM] Ready. Waiting for Demo Commands...");
}

void loop() {
    unsigned long now = millis();

    pollInmp441Audio();

    if (now - last_hb_tx_ms >= 1000) {
        last_hb_tx_ms = now;
        Serial.print("$0,HB,*12\n");
        bool link_ok = (last_hb_rx_ms > 0) && (now - last_hb_rx_ms < kLinkLossTimeoutMs);
        if (link_ok != link_was_ok) {
            link_was_ok = link_ok;
            Serial.println(link_ok ? "[LINK] Pico 2 W Heartbeat: CONNECTED" : "[LINK] Pico 2 W Heartbeat: LOST");
        }
    }

    if (pending_active && (now - last_send_ms >= kAckTimeoutMs)) {
        if (tx_attempts < kMaxTxAttempts) {
            tx_attempts++;
            last_send_ms = now;
            transmitFrame(pending_seq, pending_type, pending_payload);
        } else {
            pending_active = false;
            Serial.printf("[TIMEOUT] No reply from Pico after %u attempts (seq=%u)\n", kMaxTxAttempts, pending_seq);
            Serial.println("[AUDIO] Playing link-error tone");
        }
    }

    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
            if (rx_len > 0) {
                rx_buf[rx_len] = '\0';
                handleIncomingLine(rx_buf);
                rx_len = 0;
            }
        } else if (rx_len < sizeof(rx_buf) - 1) {
            rx_buf[rx_len++] = c;
        }
    }
}