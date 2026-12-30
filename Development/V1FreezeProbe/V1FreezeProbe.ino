// V1 USB-only diagnostic. Disconnect the XT60 before connecting USB.
// E1 initializes the shield. E2 also alternates zero-output writes. No PID.
#include <Wire.h>
#include <MPU6050_6Axis_MotionApps20.h>
#include <util/atomic.h>

#if SHIELD_INIT_ONLY || SHIELD_ALTERNATE
#if SHIELD_INIT_ONLY && SHIELD_ALTERNATE
#error Select only one shield experiment
#endif
#include <Adafruit_MotorShield.h>
Adafruit_MotorShield shield(0x60);
// AVR register-derived nominal SCL, not a waveform measurement.
uint32_t configuredHz() {
  return F_CPU / (16UL + 2UL * TWBR * (1UL << (2 * (TWSR & 3))));
}
#endif

#ifndef PROBE_HZ
#define PROBE_HZ 400000UL
#endif
// Keep IMU startup fixed while varying only the clock after shield.begin().
#ifndef POST_SHIELD_HZ
#define POST_SHIELD_HZ PROBE_HZ
#endif
#ifndef PROBE_EDGE
#define PROBE_EDGE FALLING
#endif
#ifndef RESET_AFTER_READ
#define RESET_AFTER_READ 0
#endif
#ifndef ENABLE_PAUSE_TEST
#define ENABLE_PAUSE_TEST 0
#endif

// Temporary bench panel. Never attach an LED directly to D2, SDA or SCL.
constexpr uint8_t HEART = 6, IRQ_LED = 7, DATA_LED = 12, FAULT_LED = 3;
constexpr uint8_t BUTTON = A0, KNOB = A1;
constexpr uint32_t STALE_MS = 250;
uint32_t lastEdge, panelTick, buttonChanged, marks;
bool gotEdge, gotFrame, latched, buttonRaw, pressed;
uint16_t pauseMs;
uint32_t pauseStart;

constexpr uint8_t IMU = 0x68, INT_PIN = 2;
constexpr uint8_t FIFO_COUNT = 0x72, FIFO_DATA = 0x74;
MPU6050 imu(IMU);
volatile uint32_t edges;
uint32_t seen, frames, polled, errors, timeouts, partial, resets;
uint32_t lastPoll, lastFrame, lastReport, maxGap;
uint16_t packetBytes, peak;
uint8_t lastFault, lastCode;
bool ready;

#if E22
#if !E21
#error E22 requires the E21 statistics
#endif
#include "ReportBuffer.h"
ReportBuffer reportOut;
#else
#define reportOut Serial
#endif

#if E21
#if TRACE_FIFO
#error Use only one telemetry mode
#endif
#include "E21.h"
#endif
#if TRACE_FIFO || E21
volatile uint32_t edgeUs;
uint32_t sampledEdgeUs;
#endif
#if TRACE_FIFO
uint32_t countDelay, dataDelay;
uint16_t snapshot;
uint8_t captured, failedStage;
uint8_t quaternionBytes[24][8]; // floor(1023 / 42) packets at most

// Send after the shield writes. Q14 high words match MotionApps20 1.4.4.
void emitTrace() {
  Serial.print(F("D "));
  Serial.print(snapshot);
  Serial.write(' ');
  Serial.print(countDelay);
  Serial.write(' ');
  Serial.print(dataDelay);
  Serial.write(' ');
  Serial.print(failedStage);
  for (uint8_t n = 0; n < captured; ++n) {
    Serial.write(' ');
    for (uint8_t b : quaternionBytes[n]) {
      if (b < 16) Serial.write('0');
      Serial.print(b, HEX);
    }
  }
  Serial.println();
}
#endif

void onEdge() {
#if TRACE_FIFO || E21
  edgeUs = micros();
#endif
  ++edges;
}

uint32_t edgeCount() {
  uint32_t value;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { value = edges; }
  return value;
}

// Fault register 0 marks a library operation. Code 100 is a Wire timeout,
// 101 a short read. Other codes come from endTransmission().
bool checkBus(uint8_t reg, uint8_t code) {
  if (Wire.getWireTimeoutFlag()) {
    Wire.clearWireTimeoutFlag();
    ++timeouts;
    code = 100;
  }
  if (!code) return true;
  ++errors;
  lastFault = reg;
  lastCode = code;
#if E21
  remember(stage == 4 ? 2 : 1);
#endif
  return false;
}

bool readBytesAt(uint8_t reg, uint8_t *data, uint8_t count) {
  Wire.beginTransmission(IMU);
  Wire.write(reg);
  if (!checkBus(reg, Wire.endTransmission(false))) return false;
  uint8_t got = Wire.requestFrom(IMU, count);
  if (!checkBus(reg, got == count ? 0 : 101)) return false;
  for (uint8_t i = 0; i < count; ++i) data[i] = Wire.read();
  return true;
}

#if SHIELD_ALTERNATE
uint32_t released[2], shieldErrors;
bool nextM1 = true; // March control loop starts with M1.

void releaseNext() {
  // Adafruit Motor Shield V2 1.1.4 setSpeed(0), run(RELEASE).
  // Use Wire directly so each PWM, IN1 and IN2 write returns a status.
  const uint8_t channels[2][3] = {{8, 10, 9}, {13, 11, 12}};
#if E21
  stage = 4;
#endif
  uint8_t motor = nextM1 ? 0 : 1;
  nextM1 = !nextM1;
  bool ok = true;
  for (uint8_t channel : channels[motor]) {
    uint8_t reg = 0x06 + 4 * channel;
    uint8_t payload[] = {reg, 0, 0, 0, 0};
    Wire.beginTransmission(0x60);
    Wire.write(payload, sizeof(payload));
    if (!checkBus(reg, Wire.endTransmission())) {
      ++shieldErrors;
      ok = false;
    }
  }
  if (ok) ++released[motor];
}
#endif

#ifdef FIFO_TRIAL
#include "FifoTrial.h"
#endif

void clearQueue() {
#ifdef FIFO_TRIAL
  inhibited = true;
  remember(3);
  return; // Preserve the fault instead of invoking unchecked library recovery.
#endif
#if E21
  remember(3);
#endif
  ++resets;
  imu.resetFIFO();
  checkBus(0, 0);
}

void serviceQueue(bool fallback) {
#if TRACE_FIFO
  uint8_t buf[42];
  captured = 0;
  snapshot = 65535;
  failedStage = 1;
  dataDelay = 0;
  countDelay = fallback ? 0 : micros() - sampledEdgeUs;
#else
  uint8_t buf[28];
#endif
#if E21
  stage = 1;
  latestCount = 65535;
  if (!fallback) toCount.add(micros()-sampledEdgeUs);
#endif
  if (!readBytesAt(FIFO_COUNT, buf, 2)) return;
  uint16_t count = (uint16_t(buf[0]) << 8) | buf[1];
#if TRACE_FIFO
  snapshot = count;
  failedStage = 0;
#endif
#if E21
  latestCount = count;
  if (count < 1024) ++bins[count%42];
#endif
  if (count > peak) peak = count;
  if (count >= 1024) {
    clearQueue();
    return;
  }
  // A partial packet can be in flight. Never spin waiting for more data.
  if (count % packetBytes) ++partial;
  uint8_t complete = count / packetBytes;
  for (uint8_t n = 0; n < complete; ++n) {
    // 42 bytes exceed the Uno Wire buffer. Read only the bounded snapshot.
#if TRACE_FIFO
    if (!n && !fallback) dataDelay = micros() - sampledEdgeUs;
    if (!readBytesAt(FIFO_DATA, buf, 28)) {
      failedStage = 2;
    } else if (!readBytesAt(FIFO_DATA, buf + 28, 14)) {
      failedStage = 3;
    }
    if (!failedStage) {
      for (uint8_t k = 0; k < 4; ++k) {
        quaternionBytes[n][2*k] = buf[4*k];
        quaternionBytes[n][2*k+1] = buf[4*k+1];
      }
      ++captured;
    }
    if (failedStage) {
#elif E21
    if (!n && !fallback) toData.add(micros()-sampledEdgeUs);
    stage = 2;
    if (!readBytesAt(FIFO_DATA, buf, 28)) {
      clearQueue();
      return;
    }
    uint8_t tail[14];
    stage = 3;
    if (!readBytesAt(FIFO_DATA, tail, 14)) {
#else
    if (!readBytesAt(FIFO_DATA, buf, 28) || !readBytesAt(FIFO_DATA, buf, 14)) {
#endif
      clearQueue();
      return;
    }
    uint32_t now = millis();
    if (now - lastFrame > maxGap) maxGap = now - lastFrame;
    lastFrame = now;
    gotFrame = true;
    ++frames;
#if E21
    checkPacket(buf);
#endif
    if (fallback) ++polled;
  }
  if (RESET_AFTER_READ && complete) clearQueue();
}

// A press marks the log. Only the separate stress build delays FIFO service.
// Keep the interrupt handler, LEDs and serial reporting live during the delay.
void updateButton(uint32_t now) {
  bool down = digitalRead(BUTTON) == LOW;
  if (down != buttonRaw) {
    buttonRaw = down;
    buttonChanged = now;
  }
  if (down == pressed || now - buttonChanged < 30) return;
  pressed = down;
  if (!pressed) return;
  ++marks;
#if ENABLE_PAUSE_TEST
#ifdef FIFO_TRIAL
  if (ready && (gapAt || now - lastEdge >= 50)) {
    observeGap();
  } else
#endif
  if (ready && !pauseMs) {
    pauseMs = 50 + analogRead(KNOB) * 250UL / 1023;
    pauseStart = now;
  }
#endif
  Serial.print(F("MARK ms=")); Serial.print(now);
  Serial.print(F(" pauseMs=")); Serial.println(pauseMs);
}

void updatePanel(uint32_t now) {
  if (now - panelTick < 10) return;
  panelTick = now;
  bool beat = (now / 500UL) & 1;
  digitalWrite(HEART, beat);
  digitalWrite(LED_BUILTIN, beat);
  digitalWrite(IRQ_LED, gotEdge && now - lastEdge < STALE_MS);
  digitalWrite(DATA_LED, gotFrame && now - lastFrame < STALE_MS);
  if (!ready || errors || resets || maxGap >= STALE_MS ||
      now - lastEdge >= STALE_MS || now - lastFrame >= STALE_MS) {
    latched = true;
  }
#if E21
  if (!ready) remember(7);
  if (now-lastEdge>=STALE_MS) remember(4);
  if (maxGap>=STALE_MS || now-lastFrame>=STALE_MS) remember(5);
  digitalWrite(FAULT_LED, faultLight(now));
#else
  digitalWrite(FAULT_LED, latched);
#endif
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(HEART, OUTPUT);
  pinMode(IRQ_LED, OUTPUT);
  pinMode(DATA_LED, OUTPUT);
  pinMode(FAULT_LED, OUTPUT);
  pinMode(BUTTON, INPUT_PULLUP);
  pinMode(INT_PIN, INPUT);
  Serial.print(F("BOOT hz=")); Serial.print(PROBE_HZ);
  Serial.print(F(" edge=")); Serial.print(PROBE_EDGE == FALLING ? F("fall") : F("rise"));
  Serial.print(F(" resetAfter=")); Serial.println(RESET_AFTER_READ);
  Serial.print(F("pauseTest=")); Serial.println(ENABLE_PAUSE_TEST);
#if E21
  readSlots();
#endif
  Wire.begin();
  Wire.setClock(PROBE_HZ);
  Wire.setWireTimeout(25000UL, true);
  uint8_t who;
  if (!readBytesAt(0x75, &who, 1)) {
    Serial.println(F("FAIL WHO_AM_I read"));
    return;
  }
  Serial.print(F("WHO_AM_I=0x")); Serial.println(who, HEX);
  if (who != 0x68) return;
  Serial.println(F("Starting DMP"));
  Serial.flush();
  imu.initialize();
  uint8_t status = imu.dmpInitialize();
  Serial.print(F("DMP status=")); Serial.println(status);
  if (!checkBus(0, 0) || status) return;
  packetBytes = imu.dmpGetFIFOPacketSize();
  if (packetBytes != 42) {
    Serial.println(F("FAIL expected 42-byte packets"));
    return;
  }
#if SHIELD_INIT_ONLY || SHIELD_ALTERNATE
  // Keep shield setup delays outside the packet collection window.
#if SHIELD_ALTERNATE
  Serial.print(F("E2 beforeHz="));
#else
  Serial.print(F("E1 beforeHz="));
#endif
  Serial.println(configuredHz());
  Serial.flush();
  bool shieldOK = shield.begin();
  uint32_t afterHz = configuredHz();
  bool busOK = checkBus(0, 0);
  Wire.setClock(POST_SHIELD_HZ);
  Wire.setWireTimeout(25000UL, true);
  Serial.print(F("shield=")); Serial.print(shieldOK);
  Serial.print(F(" afterHz=")); Serial.print(afterHz);
  Serial.print(F(" runHz=")); Serial.println(configuredHz());
  if (!shieldOK || !busOK || configuredHz() != POST_SHIELD_HZ) return;
#endif
  imu.setDMPEnabled(true);
  imu.resetFIFO();
  imu.getIntStatus();
  if (!checkBus(0, 0)) return;
  lastPoll = lastFrame = lastReport = lastEdge = millis();
  attachInterrupt(digitalPinToInterrupt(INT_PIN), onEdge, PROBE_EDGE);
  ready = true;
#if TRACE_FIFO
  Serial.println(F("TRACE_FIFO count countUs dataUs stage q14hex"));
#endif
#ifdef FIFO_TRIAL
  Serial.print(F("FIFO_TRIAL=")); Serial.println(FIFO_TRIAL);
#endif
  Serial.println(F("READY"));
}

void loop() {
  uint32_t now = millis();
  updateButton(now);
  if (pauseMs && now - pauseStart >= pauseMs) pauseMs = 0;
#if TRACE_FIFO || E21
  uint32_t current;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    current = edges;
    sampledEdgeUs = edgeUs;
  }
#else
  uint32_t current = edgeCount();
#endif
  static uint32_t observed;
  if (current != observed) {
    if (now - lastEdge >= STALE_MS) {
      latched = true;
#if E21
      remember(4);
#endif
    }
    observed = current;
    lastEdge = now;
    gotEdge = true;
  }
#if E21
  stage = 0;
#ifndef FIFO_TRIAL
  saveStep();
#endif
#endif
  updatePanel(now);
#ifdef FIFO_TRIAL
  if (ready && (gapAt || now - lastEdge >= 50)) {
    observeGap();
  } else
#endif
  if (ready && !pauseMs && (current != seen || now - lastPoll >= 50)) {
    bool fallback = current == seen;
    seen = current;
    lastPoll = now;
    serviceQueue(fallback);
#ifdef FIFO_TRIAL
    if (!fallback) trialReset();
#endif
#if SHIELD_ALTERNATE
    if (!fallback) releaseNext();
#endif
#if TRACE_FIFO
    emitTrace();
#endif
  }
  now = millis();
#if E22
  reportOut.drain();
  if (reportOut.pending()) return;
#endif
  if (now - lastReport < 1000) return;
  lastReport = now;
  reportOut.print(F("ms=")); reportOut.print(now);
  reportOut.print(F(" ready=")); reportOut.print(ready);
  reportOut.print(F(" latched=")); reportOut.print(latched);
  reportOut.print(F(" marks=")); reportOut.print(marks);
  reportOut.print(F(" irq=")); reportOut.print(edgeCount());
  reportOut.print(F(" frames=")); reportOut.print(frames);
  reportOut.print(F(" polled=")); reportOut.print(polled);
  reportOut.print(F(" age=")); reportOut.print(now - lastFrame);
  reportOut.print(F(" gapMax=")); reportOut.print(maxGap);
  reportOut.print(F(" fifoMax=")); reportOut.print(peak);
  reportOut.print(F(" partial=")); reportOut.print(partial);
  reportOut.print(F(" resets=")); reportOut.print(resets);
  reportOut.print(F(" errors=")); reportOut.print(errors);
  reportOut.print(F(" timeouts=")); reportOut.print(timeouts);
  reportOut.print(F(" fault=0x")); reportOut.print(lastFault, HEX);
  reportOut.print('/'); reportOut.print(lastCode);
#if SHIELD_ALTERNATE
  reportOut.print(F(" m1=")); reportOut.print(released[0]);
  reportOut.print(F(" m2=")); reportOut.print(released[1]);
  reportOut.print(F(" shieldErrors=")); reportOut.print(shieldErrors);
#endif
#if E21
#ifdef FIFO_TRIAL
  trialStats();
#else
  reportStats();
#endif
#endif
  reportOut.print(F(" SDA=")); reportOut.print(digitalRead(SDA));
  reportOut.print(F(" SCL=")); reportOut.println(digitalRead(SCL));
}
