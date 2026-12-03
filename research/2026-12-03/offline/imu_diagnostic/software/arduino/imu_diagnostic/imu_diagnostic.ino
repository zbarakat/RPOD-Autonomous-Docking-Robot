// RPOD v5: standalone MPU-6050 diagnostic. Keep motor board unpowered.
// Nano ATmega328P. Replaces wheel firmware temporarily; no motion commands.
#include <Arduino.h>
#include <Wire.h>
uint8_t addr = 0x68;
uint32_t seq = 0;
bool writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr); Wire.write(reg); Wire.write(value);
  return Wire.endTransmission() == 0;
}
bool readRegs(uint8_t reg, uint8_t *out, uint8_t n) {
  Wire.beginTransmission(addr); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr,n) != n) { while (Wire.available()) Wire.read(); return false; }
  for (uint8_t i=0;i<n;i++) out[i] = Wire.read();
  return true;
}
int16_t signedWord(const uint8_t *p) {
  return (int16_t)(((uint16_t)p[0]<<8) | p[1]);
}
void fail(const __FlashStringHelper *msg) {
  Serial.println(msg); while (true) delay(1000);
}
void setup() {
  // Match existing driver pin assignments; hold outputs low throughout.
  const uint8_t pins[] = {5,6,7,9};
  for (uint8_t i=0;i<4;i++) { digitalWrite(pins[i],LOW); pinMode(pins[i],OUTPUT); }
  Serial.begin(115200);
  Wire.begin(); Wire.setClock(100000);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(25000,true);
#else
  fail(F("ERROR: update Arduino AVR Boards core for Wire timeout"));
#endif
  delay(150);
  uint8_t id=0;
  if (!readRegs(0x75,&id,1) || id!=0x68) {
    addr=0x69;
    if (!readRegs(0x75,&id,1) || id!=0x68) fail(F("ERROR: MPU6050 WHO_AM_I not found"));
  }
  if (!writeReg(0x6B,0x80)) fail(F("ERROR: reset"));
  delay(150);
  // PLL X gyro; DLPF 3; 1 kHz / (19+1) = 50 Hz; +-250 dps, +-2g.
  if (!writeReg(0x6B,0x01) || !writeReg(0x6C,0) || !writeReg(0x1A,3) ||
      !writeReg(0x19,19) || !writeReg(0x1B,0) || !writeReg(0x1C,0) || !writeReg(0x38,1))
    fail(F("ERROR: configuration"));
  delay(100);
  const uint8_t regs[]={0x6B,0x6C,0x1A,0x19,0x1B,0x1C,0x38};
  const uint8_t vals[]={1,0,3,19,0,0,1};
  for (uint8_t i=0;i<7;i++) { uint8_t v=0; if (!readRegs(regs[i],&v,1)||v!=vals[i]) fail(F("ERROR: register readback")); }
  Serial.print(F("IMU_READY,address=")); Serial.println(addr,HEX);
  Serial.println(F("IMU,seq,t_us,ax,ay,az,temp,gx,gy,gz"));
}
void loop() {
  uint8_t status=0, raw[14];
  if (!readRegs(0x3A,&status,1)) fail(F("ERROR: status read"));
  if (!(status&1)) { delay(1); return; }
  uint32_t t=micros(); // host-independent MCU read-start time, not exact conversion time
  if (!readRegs(0x3B,raw,14)) fail(F("ERROR: sensor read"));
  Serial.print(F("IMU,")); Serial.print(seq++); Serial.print(','); Serial.print(t);
  for (uint8_t i=0;i<14;i+=2) { Serial.print(','); Serial.print(signedWord(raw+i)); }
  Serial.println();
}
