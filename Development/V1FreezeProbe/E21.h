#pragma once
#include <EEPROM.h>
#include <avr/eeprom.h>

// The final 64 bytes were verified erased on the bench. Never overwrite a slot.
struct __attribute__((packed)) FirstFault {
  uint32_t ms, packets;
  uint16_t fifo;
  uint8_t kind, reg, code, stage, check, commit;
};
static_assert(sizeof(FirstFault) == 16, "EEPROM slot size");
FirstFault first = {};
int slot = -1;
uint8_t cursor, stage;
uint16_t latestCount, bins[42];
uint32_t badNorm, remainderFrames, remainderBad;

uint8_t faultCheck(const FirstFault &f) {
  const uint8_t *bytes = (const uint8_t *)&f;
  uint8_t result = 0x21;
  for (uint8_t i=0; i<14; ++i) result ^= bytes[i];
  return result;
}

void printFault(Print &out, const FirstFault &f) {
  out.print(f.kind); out.write('/');
  out.print(f.ms); out.write('/');
  out.print(f.packets); out.write('/');
  out.print(f.fifo); out.write('/');
  out.print(f.reg, HEX); out.write('/');
  out.print(f.code); out.write('/');
  out.print(f.stage);
}

void readSlots() {
  for (int pos=EEPROM.length()-64; pos<EEPROM.length(); pos+=16) {
    FirstFault f;
    EEPROM.get(pos, f);
    if (f.commit==0xA1 && f.check==faultCheck(f)) {
      Serial.print(F("PREVIOUS ")); printFault(Serial, f); Serial.println();
    }
    bool blank = true;
    for (uint8_t i=0; i<16; ++i) if (EEPROM.read(pos+i)!=255) blank=false;
    if (blank && slot<0) slot=pos;
  }
#if E22
  Serial.print(F("E2.2 slot="));
#else
  Serial.print(F("E2.1 slot="));
#endif
  Serial.println(slot);
}

void remember(uint8_t kind) {
  if (first.kind) return;
  latched = true;
  first = {millis(), frames, latestCount, kind, lastFault, lastCode, stage, 0, 0xA1};
  first.check = faultCheck(first);
}

// One byte at a time, commit marker last. Keep servicing the FIFO.
void saveStep() {
  if (first.kind && slot>=0 && cursor<16 && eeprom_is_ready()) {
    EEPROM.update(slot+cursor, ((const uint8_t *)&first)[cursor]);
    ++cursor;
  }
}

bool faultLight(uint32_t now) {
  uint16_t phase = (now-first.ms) % 4000UL;
  return phase < first.kind*400U && phase%400 < 200;
}

struct Latency {
  uint32_t low, high, sum;
  uint16_t n;
  void add(uint32_t us) {
    if (!n || us<low) low=us;
    if (us>high) high=us;
    sum+=us;
    ++n;
  }
  void report() {
    reportOut.print(n); reportOut.write('/');
    reportOut.print(low); reportOut.write('/');
    reportOut.print(n ? sum/n : 0); reportOut.write('/');
    reportOut.print(high);
    low=high=sum=n=0;
  }
};
Latency toCount, toData;

// MotionApps20 Q14. Reject if the squared magnitude exceeds 1.02²
// before adding another word, so even malformed inputs cannot wrap.
bool normOK(const uint8_t *buf) {
  uint32_t squared=0;
  for (uint8_t k=0; k<16; k+=4) {
    int32_t v = int16_t((uint16_t(buf[k])<<8) | buf[k+1]);
    squared += uint32_t(v*v);
    if (squared > 279280248UL) return false;
  }
  return squared >= 257805412UL;
}

void checkPacket(const uint8_t *buf) {
  bool rem = latestCount%42;
  if (rem) ++remainderFrames;
  if (!normOK(buf)) {
    ++badNorm;
    if (rem) ++remainderBad;
    remember(6);
  }
}

void reportStats() {
  reportOut.print(F(" first=")); printFault(reportOut, first);
  reportOut.print(F(" bad=")); reportOut.print(badNorm);
  reportOut.print(F(" remQ=")); reportOut.print(remainderFrames);
  reportOut.print(F(" remBad=")); reportOut.print(remainderBad);
  reportOut.print(F(" countUs=")); toCount.report();
  reportOut.print(F(" dataUs=")); toData.report();
  reportOut.print(F(" hist="));
  for (uint8_t i=0; i<42; ++i) if (bins[i]) {
    reportOut.print(i); reportOut.write(':'); reportOut.print(bins[i]); reportOut.write(',');
    bins[i]=0;
  }
}
