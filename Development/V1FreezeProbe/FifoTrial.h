#pragma once
#if !E22 || !SHIELD_ALTERNATE || RESET_AFTER_READ || ENABLE_PAUSE_TEST || (FIFO_TRIAL != 0 && FIFO_TRIAL != 1)
#error Use E21 E22 SHIELD_ALTERNATE and FIFO_TRIAL=0 or 1 only
#endif
// Compare matched pre/post reads with and without a single legacy reset request.
// No retry, automatic recovery, or writes from missing/unexpected input.
uint32_t attempts, acked, skipped, preFail, postFail, changed;
uint8_t beforeCtrl, proposed, afterCtrl;
bool inhibited;
uint32_t gapAt, gapEdges;
uint16_t gapCounts[2] = {65535,65535};
uint8_t state[3] = {255,255,255}, stateValid;
uint32_t sampleAt;
bool secondDone;

void trialReset() {
  if (inhibited) return;
  stage = 5;
  ++attempts;
  beforeCtrl = proposed = afterCtrl = 255;
  if (!readBytesAt(0x6A, &beforeCtrl, 1)) {
    ++preFail;
    ++skipped;
    inhibited = true;
    return;
  }
  if (beforeCtrl != 0xC0) {
    ++changed;
    ++skipped;
    inhibited = true;
    remember(8);
    return;
  }
  proposed = beforeCtrl | 4;
  if (FIFO_TRIAL) {
    stage = 6;
    Wire.beginTransmission(IMU);
    Wire.write(0x6A);
    Wire.write(proposed);
    if (!checkBus(0x6A, Wire.endTransmission())) {
      inhibited = true;
      return;
    }
    ++acked;
  }
  stage = 7;
  if (!readBytesAt(0x6A, &afterCtrl, 1)) {
    ++postFail;
    inhibited = true;
  } else if (afterCtrl != beforeCtrl) {
    ++changed;
    inhibited = true;
    remember(8);
  }
}

uint16_t observeCount() {
  uint8_t b[2];
  if (!readBytesAt(FIFO_COUNT, b, 2)) return 65535;
  return (uint16_t(b[0]) << 8) | b[1];
}

// Freeze writes and FIFO draining on first missing-edge window.
void observeGap() {
  stage = 8;
  if (!gapAt) {
    gapAt = millis();
    gapEdges = edgeCount();
    inhibited = true;
    remember(4);
    const uint8_t regs[] = {0x6A, 0x38, 0x6B};
    for (uint8_t i=0; i<3; ++i)
      if (readBytesAt(regs[i], state+i, 1)) stateValid |= 1 << i;
    gapCounts[0] = observeCount();
    sampleAt = millis();
  } else if (!secondDone && millis()-sampleAt >= 50) {
    gapCounts[1] = observeCount();
    secondDone = true;
  }
}

void trialStats() {
  reportOut.print(F(" first=")); printFault(reportOut, first);
  reportOut.print(F(" bad=")); reportOut.print(badNorm);
  reportOut.print(F(" mode=")); reportOut.print(FIFO_TRIAL);
  reportOut.print(F(" tries=")); reportOut.print(attempts);
  reportOut.print(F(" ack=")); reportOut.print(acked);
  reportOut.print(F(" skip=")); reportOut.print(skipped);
  reportOut.print(F(" preFail=")); reportOut.print(preFail);
  reportOut.print(F(" postFail=")); reportOut.print(postFail);
  reportOut.print(F(" changed=")); reportOut.print(changed);
  reportOut.print(F(" ctrl=")); reportOut.print(beforeCtrl,HEX);
  reportOut.write('/'); reportOut.print(proposed,HEX);
  reportOut.write('/'); reportOut.print(afterCtrl,HEX);
  reportOut.print(F(" gapAt=")); reportOut.print(gapAt);
  if (gapAt) {
    reportOut.print(F(" edgesAt=")); reportOut.print(gapEdges);
    reportOut.print(F(" state=")); reportOut.print(stateValid);
    for (uint8_t b : state) { reportOut.write('/'); reportOut.print(b,HEX); }
    reportOut.print(F(" counts=")); reportOut.print(gapCounts[0]);
    reportOut.write('/'); reportOut.print(gapCounts[1]);
  }
}
