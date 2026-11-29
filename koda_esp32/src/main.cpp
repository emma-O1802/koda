#include <Arduino.h>

String lineBuf = "";
unsigned long lastSend = 0;
uint8_t seqNum = 0;

static uint8_t crc8(const char *s) {
  uint8_t c = 0;
  while (*s) {
    c ^= (uint8_t)*s++;
    for (int i = 0; i < 8; i++)
      c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}

static void sendFrame(uint8_t seq, const char *type, const char *payload) {
  char body[48];
  snprintf(body, sizeof(body), "%u,%s,%s", seq, type, payload);
  Serial.printf("$%s*%02X\n", body, crc8(body));
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("[KODA ESP32-S3] Ready.");
}

void loop() {
  if (millis() - lastSend > 10000) {
    seqNum++;
    if (seqNum == 0) seqNum = 1;  // seq 0 is reserved for heartbeats
    sendFrame(seqNum, "CMD", "CUT_GAS");
    lastSend = millis();
  }

  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineBuf.length() > 0) {
        lineBuf.trim();
        // لو السطر جاي من الـ Pico (إنذار أو حالة)، اعرضه فقط ولا تعيد إرساله
        if (lineBuf.startsWith("ALERT:") || lineBuf.startsWith("SAFE|") ||
            lineBuf.startsWith("ACK:") || lineBuf.startsWith("STATUS|") ||
            lineBuf.startsWith("[")) {
          // يتم عرضه في تيرمينال الجسر مباشرة بدون إعادته للـ Pico
        } else if (lineBuf.startsWith("CMD:")) {
          // أمر منك أنت -> أرسله للـ Pico
          Serial.println(lineBuf);
        }
        lineBuf = "";
      }
    } else {
      lineBuf += c;
    }
  }
}