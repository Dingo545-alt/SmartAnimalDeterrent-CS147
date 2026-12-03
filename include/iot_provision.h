#pragma once
#include <Arduino.h>

// Serial provisioning helpers. These block, so only call them from setup()/PROVISION.

// Read a Serial line. timeoutMs = 0 waits forever; "" on timeout.
inline String iotReadLine(uint32_t timeoutMs = 0, size_t maxLen = 96) {
  String line;
  const uint32_t start = millis();
  while (timeoutMs == 0 || millis() - start < timeoutMs) {
    while (Serial.available()) {
      char c = (char)Serial.read();
      if (c == '\r') continue;
      if (c == '\n') { line.trim(); return line; }
      if (line.length() < maxLen) line += c;
    }
    delay(5);
  }
  return String();
}

// Prompt and read a trimmed answer.
inline String iotAsk(const char* prompt) {
  Serial.print(prompt);
  Serial.print(" ");
  String v = iotReadLine(0);
  Serial.println();
  return v;
}

// Mask a secret for printing.
inline String iotMasked(const String& secret) {
  if (secret.length() == 0) return String("(empty)");
  return String("********  (") + String((unsigned)secret.length()) + " characters)";
}

// Strip scheme/port/path: "mqtts://host:8883" -> "host".
inline String iotCleanHost(String h) {
  h.trim();
  if (h.startsWith("mqtts://")) h = h.substring(8);
  if (h.startsWith("ssl://"))   h = h.substring(6);
  int colon = h.indexOf(':');
  if (colon >= 0) h = h.substring(0, colon);
  int slash = h.indexOf('/');
  if (slash >= 0) h = h.substring(0, slash);
  return h;
}
