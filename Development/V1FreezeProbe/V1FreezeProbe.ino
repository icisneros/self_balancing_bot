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

void onEdge() { ++edges; }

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

void clearQueue() {
  ++resets;
  imu.resetFIFO();
  checkBus(0, 0);
}

void serviceQueue(bool fallback) {
  uint8_t buf[28];
  if (!readBytesAt(FIFO_COUNT, buf, 2)) return;
  uint16_t count = (uint16_t(buf[0]) << 8) | buf[1];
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
    if (!readBytesAt(FIFO_DATA, buf, 28) || !readBytesAt(FIFO_DATA, buf, 14)) {
      clearQueue();
      return;
    }
    uint32_t now = millis();
    if (now - lastFrame > maxGap) maxGap = now - lastFrame;
    lastFrame = now;
    gotFrame = true;
    ++frames;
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
  digitalWrite(FAULT_LED, latched);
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
  Wire.setClock(PROBE_HZ);
  Wire.setWireTimeout(25000UL, true);
  Serial.print(F("shield=")); Serial.print(shieldOK);
  Serial.print(F(" afterHz=")); Serial.print(afterHz);
  Serial.print(F(" runHz=")); Serial.println(configuredHz());
  if (!shieldOK || !busOK || configuredHz() != PROBE_HZ) return;
#endif
  imu.setDMPEnabled(true);
  imu.resetFIFO();
  imu.getIntStatus();
  if (!checkBus(0, 0)) return;
  lastPoll = lastFrame = lastReport = lastEdge = millis();
  attachInterrupt(digitalPinToInterrupt(INT_PIN), onEdge, PROBE_EDGE);
  ready = true;
  Serial.println(F("READY"));
}

void loop() {
  uint32_t now = millis();
  updateButton(now);
  if (pauseMs && now - pauseStart >= pauseMs) pauseMs = 0;
  uint32_t current = edgeCount();
  static uint32_t observed;
  if (current != observed) {
    if (now - lastEdge >= STALE_MS) latched = true;
    observed = current;
    lastEdge = now;
    gotEdge = true;
  }
  updatePanel(now);
  if (ready && !pauseMs && (current != seen || now - lastPoll >= 50)) {
    bool fallback = current == seen;
    seen = current;
    lastPoll = now;
    serviceQueue(fallback);
#if SHIELD_ALTERNATE
    if (!fallback) releaseNext();
#endif
  }
  now = millis();
  if (now - lastReport < 1000) return;
  lastReport = now;
  Serial.print(F("ms=")); Serial.print(now);
  Serial.print(F(" ready=")); Serial.print(ready);
  Serial.print(F(" latched=")); Serial.print(latched);
  Serial.print(F(" marks=")); Serial.print(marks);
  Serial.print(F(" irq=")); Serial.print(edgeCount());
  Serial.print(F(" frames=")); Serial.print(frames);
  Serial.print(F(" polled=")); Serial.print(polled);
  Serial.print(F(" age=")); Serial.print(now - lastFrame);
  Serial.print(F(" gapMax=")); Serial.print(maxGap);
  Serial.print(F(" fifoMax=")); Serial.print(peak);
  Serial.print(F(" partial=")); Serial.print(partial);
  Serial.print(F(" resets=")); Serial.print(resets);
  Serial.print(F(" errors=")); Serial.print(errors);
  Serial.print(F(" timeouts=")); Serial.print(timeouts);
  Serial.print(F(" fault=0x")); Serial.print(lastFault, HEX);
  Serial.print('/'); Serial.print(lastCode);
#if SHIELD_ALTERNATE
  Serial.print(F(" m1=")); Serial.print(released[0]);
  Serial.print(F(" m2=")); Serial.print(released[1]);
  Serial.print(F(" shieldErrors=")); Serial.print(shieldErrors);
#endif
  Serial.print(F(" SDA=")); Serial.print(digitalRead(SDA));
  Serial.print(F(" SCL=")); Serial.println(digitalRead(SCL));
}
