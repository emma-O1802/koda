#include <Arduino.h>

String lineBuf = "";
String uart0Buf = "";
unsigned long lastSend = 0;
unsigned long lastHbSent = 0;
unsigned long lastHbRx = 0;
bool linkOk = true;
uint8_t seqNum = 0;

// Command waiting for ACK/REFUSED
bool pending = false;
uint8_t pendingSeq = 0;
char pendingFrame[64];
uint8_t attempts = 0;
unsigned long lastTry = 0;
const unsigned long RETRY_MS = 200;
const uint8_t MAX_ATTEMPTS = 3;
const unsigned long HB_TIMEOUT_MS = 3000;

static uint8_t crc8(const char *s, size_t n) {
  uint8_t c = 0;
  for (size_t i = 0; i < n; i++) {
    c ^= (uint8_t)s[i];
    for (int b = 0; b < 8; b++)
      c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}

static void buildFrame(char *out, size_t outSize, uint8_t seq,
                       const char *type, const char *payload) {
  char body[48];
  snprintf(body, sizeof(body), "%u,%s,%s", seq, type, payload);
  snprintf(out, outSize, "$%s*%02X", body, crc8(body, strlen(body)));
}

static void sendCommand(const char *payload) {
  seqNum++;
  if (seqNum == 0) seqNum = 1;  // seq 0 is reserved for heartbeats
  pendingSeq = seqNum;
  buildFrame(pendingFrame, sizeof(pendingFrame), seqNum, "CMD", payload);
  Serial.println(pendingFrame);
  Serial0.println(pendingFrame);
  pending = true;
  attempts = 1;
  lastTry = millis();
}

static void handleFrame(const String &line) {
  int star = line.lastIndexOf('*');
  if (!line.startsWith("$") || star < 0 || (int)line.length() - star != 3) return;
  String body = line.substring(1, star);
  uint8_t rx = (uint8_t)strtoul(line.substring(star + 1).c_str(), nullptr, 16);
  if (crc8(body.c_str(), body.length()) != rx) return;

  int c1 = body.indexOf(',');
  int c2 = body.indexOf(',', c1 + 1);
  if (c1 < 0 || c2 < 0) return;

  int seq = body.substring(0, c1).toInt();
  String type = body.substring(c1 + 1, c2);
  String payload = body.substring(c2 + 1);

  if (type == "HB") {
    lastHbRx = millis();
    return;
  }

  if (pending && seq == pendingSeq && (type == "ACK" || type == "REFUSED")) {
    pending = false;
    Serial.printf("[KODA] %s %s (seq %d)\n", type.c_str(), payload.c_str(), seq);
  }
}

static void processIncomingLine(String &buf) {
  buf.trim();
  if (buf.length() == 0) return;
  if (buf.startsWith("$")) {
    handleFrame(buf);
  } else if (buf.startsWith("ALERT:")) {
    Serial.println("[PICO ALERT] " + buf);
    } else if (buf.startsWith("WARN:")) {
    Serial.println("[PICO WARN] " + buf);
  } else if (buf.startsWith("CMD:")) {
    Serial.println(buf);
    Serial0.println(buf);
  }
}

void setup() {
  Serial.begin(115200);
  Serial0.begin(115200);
  delay(1000);
  Serial.println("[KODA ESP32-S3] Ready.");
}

void loop() {
  unsigned long now = millis();

  // Heartbeat out, once per second
  if (now - lastHbSent >= 1000) {
    char hb[32];
    buildFrame(hb, sizeof(hb), 0, "HB", "");
    Serial.println(hb);
    Serial0.println(hb);
    lastHbSent = now;
  }

  // New command every 10 s, only when none is waiting for a reply
  if (!pending && now - lastSend > 10000) {
    sendCommand("CUT_GAS");
    lastSend = now;
  }

  // Retry the same frame (same seq), up to MAX_ATTEMPTS in total
  if (pending && now - lastTry >= RETRY_MS) {
    if (attempts < MAX_ATTEMPTS) {
      Serial.println(pendingFrame);
      Serial0.println(pendingFrame);
      attempts++;
      lastTry = now;
    } else {
      pending = false;
      Serial.printf("[KODA] No reply to seq %u, giving up\n", pendingSeq);
    }
  }

  // Link status from the Pico's heartbeat
  bool ok = (now - lastHbRx) < HB_TIMEOUT_MS;
  if (ok != linkOk) {
    linkOk = ok;
    Serial.println(ok ? "[KODA] Link OK" : "[KODA] Link LOST");
  }

  // Read from USB CDC Serial
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineBuf.length() > 0) {
        processIncomingLine(lineBuf);
        lineBuf = "";
      }
    } else {
      lineBuf += c;
    }
  }

  // Read from UART0 (Serial0 - Wokwi RFC2217 port 4000)
  while (Serial0.available() > 0) {
    char c = (char)Serial0.read();
    if (c == '\n' || c == '\r') {
      if (uart0Buf.length() > 0) {
        processIncomingLine(uart0Buf);
        uart0Buf = "";
      }
    } else {
      uart0Buf += c;
    }
  }
}