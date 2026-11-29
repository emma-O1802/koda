#include <Arduino.h>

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
    strncpy(pending_payload, payload, sizeof(pending_payload) - 1);
    pending_active = true;
    retry_count = 0;
    last_send_ms = millis();
    transmitFrame(pending_seq, pending_type, pending_payload);
    Serial.printf("[KODA TX] %s %s (seq %u)\n", pending_type, pending_payload, pending_seq);
}

void handleLine(char *line) {
    while (*line == ' ' || *line == '\t') line++;
    size_t len = strlen(line);
    while (len > 0 && (line[len - 1] == ' ' || line[len - 1] == '\t')) {
        line[--len] = '\0';
    }
    if (len == 0) return;

    // 1. إطارات UART القادمة من Pico W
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

    // 2. رسائل الحالة القادمة من Pico W
    if (strncmp(line, "ALERT:", 6) == 0) {
        Serial.printf("[PICO ALERT] %s\n", line);
        return;
    }
    if (strncmp(line, "WARN:", 5) == 0) {
        Serial.printf("[PICO WARN] %s\n", line);
        return;
    }
    if (strncmp(line, "SAFE|", 5) == 0 || line[0] == '[') {
        return;
    }

    // 3. أوامر المستخدم المكتوبة في التيرمينال
    for (size_t i = 0; line[i]; ++i) line[i] = toupper(line[i]);

    if (strcmp(line, "CUT_GAS") == 0 || strcmp(line, "1") == 0) {
        sendKodaCommand("CMD", "CUT_GAS");
    } else if (strcmp(line, "CUT_PWR") == 0 || strcmp(line, "2") == 0) {
        sendKodaCommand("CMD", "CUT_PWR");
    } else if (strcmp(line, "RESTORE") == 0 || strcmp(line, "3") == 0) {
        sendKodaCommand("CMD", "RESTORE");
    } else if (strcmp(line, "STATUS") == 0 || strcmp(line, "4") == 0) {
        sendKodaCommand("STATUS", "ALL");
    } else {
        Serial.println("Commands: [1] CUT_GAS | [2] CUT_PWR | [3] RESTORE | [4] STATUS");
    }
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("\n[KODA ESP32-S3] Ready.");
    Serial.println("Commands: [1] CUT_GAS | [2] CUT_PWR | [3] RESTORE | [4] STATUS");
}

void loop() {
    unsigned long now = millis();

    if (now - last_hb_tx_ms >= 1000) {
        last_hb_tx_ms = now;
        Serial.print("$0,HB,*12\n");
        bool link_ok = (last_hb_rx_ms > 0) && (now - last_hb_rx_ms < 4000);
        if (link_ok != link_was_ok) {
            link_was_ok = link_ok;
            Serial.println(link_ok ? "[KODA] Link OK" : "[KODA] Link LOST");
        }
    }

    if (pending_active && (now - last_send_ms >= 500)) {
        if (retry_count < 5) {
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