// V1 USB-only diagnostic. Disconnect the XT60 before connecting USB.
// No motor library, shield commands, PID or dependence on the lost pitch remap.
#include <Wire.h>
#include <MPU6050_6Axis_MotionApps20.h>
#include <util/atomic.h>

#ifndef PROBE_HZ
#define PROBE_HZ 400000UL
#endif
#ifndef PROBE_EDGE
#define PROBE_EDGE FALLING
#endif
#ifndef RESET_AFTER_READ
#define RESET_AFTER_READ 0
#endif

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
    ++frames;
    if (fallback) ++polled;
  }
  if (RESET_AFTER_READ && complete) clearQueue();
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(INT_PIN, INPUT);
  Serial.print(F("BOOT hz=")); Serial.print(PROBE_HZ);
  Serial.print(F(" edge=")); Serial.print(PROBE_EDGE == FALLING ? F("fall") : F("rise"));
  Serial.print(F(" resetAfter=")); Serial.println(RESET_AFTER_READ);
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
  imu.setDMPEnabled(true);
  imu.resetFIFO();
  imu.getIntStatus();
  if (!checkBus(0, 0)) return;
  lastPoll = lastFrame = lastReport = millis();
  attachInterrupt(digitalPinToInterrupt(INT_PIN), onEdge, PROBE_EDGE);
  ready = true;
  Serial.println(F("READY"));
}

void loop() {
  uint32_t now = millis();
  digitalWrite(LED_BUILTIN, (now / 500UL) & 1);
  uint32_t current = edgeCount();
  if (ready && (current != seen || now - lastPoll >= 50)) {
    bool fallback = current == seen;
    seen = current;
    lastPoll = now;
    serviceQueue(fallback);
  }
  now = millis();
  if (now - lastReport < 1000) return;
  lastReport = now;
  Serial.print(F("ms=")); Serial.print(now);
  Serial.print(F(" ready=")); Serial.print(ready);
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
  Serial.print(F(" SDA=")); Serial.print(digitalRead(SDA));
  Serial.print(F(" SCL=")); Serial.println(digitalRead(SCL));
}
