/* RPOD v5 supervised powered bench test. Nano ATmega328P.
   Explicit one-shot ARM required; wheels suspended on stable support.
   Wheel PI code is preserved from baseline wheel_pi_bench.ino.
   Keep motor board OFF for initial USB telemetry test.
   Reverse inhibited due to unresolved right DIR fault. Wheels raised only.
   Existing verified pin assignments and quadrature decoder retained.
   PWM ceiling 50/255; maximum run 2000 ms; no automatic restart.
   COUNTS_PER_REV nominal, gains provisional. Not hardware-tested.
*/
#include <Arduino.h>
#include <Wire.h>
#include <avr/interrupt.h>
#include <util/atomic.h>
#include <stdlib.h>
#include <string.h>

const uint8_t L_DIR=7, L_PWM=5, R_DIR=9, R_PWM=6;
const uint8_t L_A=2, L_B=4, R_A=3, R_B=8;
const float COUNTS_PER_REV=1440.0f;
const uint8_t MAX_PWM=50;
const bool MOTION_ENABLED = true;
bool armed = false;
unsigned long armedAt = 0;
bool imuOK = false;
const unsigned long SAMPLE_MS=100, MAX_RUN_MS=2000;
const float KP=0.7f, KI=2.0f;

volatile int32_t leftCount = 0, rightCount = 0;
volatile uint8_t lastL = 0, lastR = 0;
// Index: old AB * 4 + new AB. B leading A gives positive counts.
const int8_t quadrature[16] = {0,1,-1,0, -1,0,0,1, 1,0,0,-1, 0,-1,1,0};

static inline void updateEncoders() {
  uint8_t d = PIND, b = PINB;
  uint8_t l = ((d & _BV(PD2)) ? 2 : 0) | ((d & _BV(PD4)) ? 1 : 0);
  uint8_t r = ((d & _BV(PD3)) ? 2 : 0) | ((b & _BV(PB0)) ? 1 : 0);
  leftCount += quadrature[(lastL << 2) | l];
  rightCount += quadrature[(lastR << 2) | r];
  lastL = l;
  lastR = r;
}
ISR(PCINT2_vect) { updateEncoders(); }
ISR(PCINT0_vect) { updateEncoders(); }

void snapshot(int32_t &l, int32_t &r) {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    l = leftCount;
    r = rightCount;
  }
}


char mode=0;
int targetL=0, targetR=0;
uint8_t pwmL=0, pwmR=0;
float iL=0, iR=0;
int32_t prevL=0, prevR=0;
unsigned long startMs=0, lastMs=0, durationMs=0, lastMotionL=0, lastMotionR=0;
char input[48];
uint8_t inputLen=0;
bool overflow=false;

void applyPWM(uint8_t l, uint8_t r) {
  pwmL=l; pwmR=r;
  digitalWrite(L_DIR, LOW); digitalWrite(R_DIR, LOW);
  analogWrite(L_PWM,l); analogWrite(R_PWM,r);
}
void stopMotors() {
  armed=false;
  applyPWM(0,0); mode=0; targetL=0; targetR=0; iL=0; iR=0;
}
float feedforward(int target, bool right) {
  return target ? 10.0f + (right ? 1.0f : 0.8f)*target : 0.0f;
}
uint8_t bounded(float value) {
  if (value<=0) return 0;
  if (value>=MAX_PWM) return MAX_PWM;
  return (uint8_t)(value+0.5f);
}
uint8_t piStep(int target, float rpm, float dt, float &integral, bool right) {
  if (!target) { integral=0; return 0; }
  float e=target-rpm;
  float ff=feedforward(target,right);
  float candidate=integral+KI*e*dt;
  float raw=ff+KP*e+candidate;
  // Conditional integration prevents windup against the PWM limits.
  if ((raw>=0 && raw<=MAX_PWM) || (raw>MAX_PWM && e<0) || (raw<0 && e>0)) {
    integral=candidate;
  }
  return bounded(ff+KP*e+integral);
}
void startRun(char m, int l, int r, unsigned long ms) {
  stopMotors();
  snapshot(prevL,prevR);
  mode=m; targetL=l; targetR=r; durationMs=ms;
  startMs=lastMs=lastMotionL=lastMotionR=millis();
  if (m=='P') applyPWM(l,r);
  else applyPWM(bounded(feedforward(l,false)),bounded(feedforward(r,true)));
  Serial.println(F("START"));
}
void reportSample(unsigned long now, bool finalSample) {
  unsigned long dt=now-lastMs;
  if (!dt) return;
  int32_t l,r; snapshot(l,r);
  int32_t dl=l-prevL, dr=r-prevR;
  prevL=l; prevR=r; lastMs=now;
  float scale=60000.0f/(COUNTS_PER_REV*dt);
  float rpmL=dl*scale, rpmR=dr*scale;
  if (dl>0) lastMotionL=now;
  if (dr>0) lastMotionR=now;
  bool fault=(targetL>0 && dl < -5) || (targetR>0 && dr < -5) ||
             (targetL>0 && now-lastMotionL>=500) ||
             (targetR>0 && now-lastMotionR>=500);
  // Record actual PWM used during the preceding sample interval.
  char sampleMode=mode; int tL=targetL,tR=targetR;
  uint8_t usedL=pwmL, usedR=pwmR;
  if (fault || finalSample) stopMotors();
  else if (mode=='V') applyPWM(piStep(targetL,rpmL,dt/1000.0f,iL,false),
                               piStep(targetR,rpmR,dt/1000.0f,iR,true));
  Serial.print(F("DATA,")); Serial.print(now-startMs); Serial.print(',');
  Serial.print(sampleMode); Serial.print(','); Serial.print(tL); Serial.print(',');
  Serial.print(tR); Serial.print(','); Serial.print(dt); Serial.print(',');
  Serial.print(dl); Serial.print(','); Serial.print(dr); Serial.print(',');
  Serial.print(rpmL,2); Serial.print(','); Serial.print(rpmR,2); Serial.print(',');
  Serial.print(usedL); Serial.print(','); Serial.println(usedR);
  if (fault) Serial.println(F("FAULT ENCODER MOTION; STOPPED"));
  else if (finalSample) Serial.println(F("DONE STOPPED"));
}
void serviceRun() {
  if (!mode) return;
  unsigned long now=millis();
  bool expired=now-startMs>=durationMs;
  if (expired || now-lastMs>=SAMPLE_MS) reportSample(now,expired);
}
void handleLine(char *line) {
  if (!strcmp(line,"S")) { stopMotors(); Serial.println(F("STOPPED")); return; }
  if (!strcmp(line,"C")) {
    int32_t l,r; snapshot(l,r);
    Serial.print(F("COUNTS L=")); Serial.print(l); Serial.print(F(" R=")); Serial.println(r); return;
  }
  if (mode) { Serial.println(F("BUSY")); return; }
  if (!strcmp(line,"ARM")) {
    if (!imuOK) { stopMotors(); Serial.println(F("ERROR IMU NOT READY")); return; }
    armed=true; armedAt=millis(); Serial.println(F("ARMED ONE PULSE; 10 SEC")); return;
  }
  char *m=strtok(line," ");
  if (!m || strlen(m)!=1 || *m!='V') { Serial.println(F("ERROR COMMAND")); return; }
  long values[3];
  for (uint8_t k=0;k<3;k++) {
    char *token=strtok(NULL," "), *end;
    if (!token) { Serial.println(F("ERROR ARGUMENTS")); return; }
    values[k]=strtol(token,&end,10);
    if (*end || end==token) { Serial.println(F("ERROR ARGUMENTS")); return; }
  }
  if (strtok(NULL," ")) { Serial.println(F("ERROR ARGUMENTS")); return; }
  long limit=15;
  if (values[0]!=values[1] || values[0]<0 || values[0]>limit || values[1]<0 || values[1]>limit ||
      (values[0]==0 && values[1]==0) || values[2]<300 || values[2]>1000 ||
      (*m=='V' && ((values[0]>0 && values[0]<10) || (values[1]>0 && values[1]<10)))) {
    Serial.println(F("ERROR RANGE")); return;
  }
  if (!MOTION_ENABLED || !imuOK || !armed || millis()-armedAt>10000UL) {
    stopMotors();
    Serial.println(F("ERROR NOT ARMED OR IMU FAULT; STOPPED"));
    return;
  }
  startRun(*m,values[0],values[1],values[2]);
}

// Bounded I2C transactions, matching the verified diagnostic register settings.
uint8_t imuAddr = 0x68;
uint32_t navSeq = 0, lastPollUs = 0;
bool imuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(imuAddr);
  Wire.write(reg); Wire.write(value);
  return Wire.endTransmission() == 0;
}
bool imuRead(uint8_t reg, uint8_t *out, uint8_t n) {
  Wire.beginTransmission(imuAddr); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(imuAddr, n) != n) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (uint8_t i=0; i<n; i++) out[i]=Wire.read();
  return true;
}
int16_t imuWord(const uint8_t *p) {
  return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}
bool initIMU() {
  Wire.begin(); Wire.setClock(100000);
#if defined(WIRE_HAS_TIMEOUT) || defined(ARDUINO_ARCH_AVR)
  Wire.setWireTimeout(3000, true);
#else
  return false;
#endif
  delay(150);
  uint8_t id=0;
  if (!imuRead(0x75,&id,1) || id!=0x68) {
    imuAddr=0x69;
    if (!imuRead(0x75,&id,1) || id!=0x68) return false;
  }
  if (!imuWrite(0x6B,0x80)) return false;
  delay(150);
  const uint8_t regs[]={0x6B,0x6C,0x1A,0x19,0x1B,0x1C,0x38};
  const uint8_t vals[]={1,0,3,19,0,0,1};
  for (uint8_t i=0; i<7; i++) if (!imuWrite(regs[i],vals[i])) return false;
  delay(100);
  for (uint8_t i=0; i<7; i++) {
    uint8_t v=0;
    if (!imuRead(regs[i],&v,1) || v!=vals[i]) return false;
  }
  return true;
}
void imuFault() {
  stopMotors(); imuOK=false;
  Serial.println(F("FAULT IMU; STOPPED; RESET REQUIRED"));
}
void serviceNav() {
  if (!imuOK) return;
  uint32_t now=micros();
  // Poll readiness at most every 1 ms; no blocking wait for a new sample.
  if ((uint32_t)(now-lastPollUs)<1000UL) return;
  lastPollUs=now;
  uint8_t status=0, raw[14];
  if (!imuRead(0x3A,&status,1)) { imuFault(); return; }
  if (!(status&1)) return;
  // Encoder snapshot and MCU timestamp at IMU burst-read start.
  // Timestamp is not the exact IMU conversion time.
  uint32_t stamp;
  int32_t l,r;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    stamp=micros(); l=leftCount; r=rightCount;
  }
  if (!imuRead(0x3B,raw,14)) { imuFault(); return; }
  Serial.print(F("NAV,")); Serial.print(navSeq++);
  Serial.print(','); Serial.print(stamp);
  Serial.print(','); Serial.print(l);
  Serial.print(','); Serial.print(r);
  for (uint8_t i=0;i<14;i+=2) {
    Serial.print(','); Serial.print(imuWord(raw+i));
  }
  Serial.println();
}

void setup() {
  digitalWrite(L_PWM,LOW); digitalWrite(R_PWM,LOW);
  digitalWrite(L_DIR,LOW); digitalWrite(R_DIR,LOW);
  pinMode(L_PWM,OUTPUT); pinMode(R_PWM,OUTPUT);
  pinMode(L_DIR,OUTPUT); pinMode(R_DIR,OUTPUT);
  stopMotors();
  // Pololu board normally provides external encoder pull-ups to its 5V VREG.
  pinMode(L_A, INPUT); pinMode(L_B, INPUT);
  pinMode(R_A, INPUT); pinMode(R_B, INPUT);
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    uint8_t d = PIND, b = PINB;
    lastL = ((d & _BV(PD2)) ? 2 : 0) | ((d & _BV(PD4)) ? 1 : 0);
    lastR = ((d & _BV(PD3)) ? 2 : 0) | ((b & _BV(PB0)) ? 1 : 0);
    PCMSK2 |= _BV(PCINT18) | _BV(PCINT19) | _BV(PCINT20);
    PCMSK0 |= _BV(PCINT0);
    PCIFR = _BV(PCIF2) | _BV(PCIF0);
    PCICR |= _BV(PCIE2) | _BV(PCIE0);
  }
  Serial.begin(115200);
  Serial.println(F("RPOD V5 POWERED BENCH; DISARMED"));
  imuOK=initIMU();
  if (!imuOK) { imuFault(); return; }
  Serial.print(F("IMU_READY,address=")); Serial.println(imuAddr,HEX);
  Serial.println(F("NAV,seq,t_us,countL,countR,ax,ay,az,temp,gx,gy,gz"));
}
void loop() {
  if (armed && millis()-armedAt>10000UL) armed=false;
  serviceRun();
  serviceNav();
  if (Serial.available()) {
    char c=Serial.read();
    if (c=='\r') return;
    if (c=='\n') {
      if (overflow) { stopMotors(); Serial.println(F("ERROR INPUT OVERFLOW; STOPPED")); }
      else if (inputLen) { input[inputLen]='\0'; handleLine(input); }
      inputLen=0; overflow=false;
    } else if (!overflow) {
      if (inputLen<sizeof(input)-1) input[inputLen++]=c;
      else { overflow=true; stopMotors(); }
    }
  }
}
