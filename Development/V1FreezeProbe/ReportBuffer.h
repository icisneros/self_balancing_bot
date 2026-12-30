#pragma once

// Uno: only the main loop writes the UART. Never wait for a free TX slot.
class ReportBuffer : public Print {
  uint8_t data[544];
  uint16_t used = 0, sent = 0;
  bool overflow = false;
public:
  size_t write(uint8_t c) override {
    if (used == sizeof(data)) {
      overflow = true;
      return 0;
    }
    data[used++] = c;
    return 1;
  }

  void drain() {
    if (overflow) {
      // Discard the entire line before transmitting any of it.
      used = sent = 0;
      overflow = false;
      println(F("REPORT_OVERFLOW"));
    }
    if (sent == used) return;
    int freeBytes = Serial.availableForWrite();
    if (freeBytes <= 0) return;
    uint16_t n = used - sent;
    if (n > 16) n = 16;
    if (n > freeBytes) n = freeBytes;
    sent += Serial.write(data + sent, n);
    if (sent == used) sent = used = 0;
  }

  bool pending() const { return sent != used; }
};
