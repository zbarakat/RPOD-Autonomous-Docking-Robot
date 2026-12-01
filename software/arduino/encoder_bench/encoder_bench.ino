/* RPOD encoder bench v2 - Arduino Nano ATmega328P.
   Motor pins from prior test; encoder wiring MUST be verified.
   Full quadrature (4x), nominal 1440 counts/wheel revolution.
   Raised-wheel test only. No continuous drive or PID in this sketch.
   Keep the motor board off during uploads; verify common ground and power rails.
*/
#include <Arduino.h>
#include <avr/interrupt.h>
#include <util/atomic.h>

const uint8_t L_DIR = 7, L_PWM = 5, R_DIR = 9, R_PWM = 6;
const uint8_t L_A = 2, L_B = 4, R_A = 3, R_B = 8;
const uint8_t TEST_PWM = 50;
const unsigned long TEST_MS = 350;
const float COUNTS_PER_REV = 1440.0f;

volatile int32_t leftCount = 0, rightCount = 0;
volatile uint8_t lastL = 0, lastR = 0;
// Index: old AB * 4 + new AB. B leading A gives positive counts.
const int8_t quadrature[16] = {0,1,-1,0, -1,0,0,1, 1,0,0,-1, 0,-1,1,0};

bool moving = false;
unsigned long startTime = 0;
int32_t startL = 0, startR = 0;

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

void stopMotors() {
  analogWrite(L_PWM, 0);
  analogWrite(R_PWM, 0);
}

void setMotor(uint8_t dir, uint8_t pwm, int8_t direction) {
  analogWrite(pwm, 0);
  digitalWrite(dir, direction < 0 ? HIGH : LOW);
  if (direction != 0) analogWrite(pwm, TEST_PWM);
}

void startPulse(int8_t l, int8_t r) {
  stopMotors();
  snapshot(startL, startR);
  startTime = millis();
  moving = true;
  setMotor(L_DIR, L_PWM, l);
  setMotor(R_DIR, R_PWM, r);
}

void finishPulse() {
  stopMotors();
  unsigned long elapsed = millis() - startTime;
  int32_t l, r;
  snapshot(l, r);
  moving = false;
  int32_t dl = l - startL, dr = r - startR;
  float scale = elapsed ? 60000.0f / (COUNTS_PER_REV * elapsed) : 0.0f;
  Serial.print(F("DONE ms=")); Serial.print(elapsed);
  Serial.print(F(" dL=")); Serial.print(dl);
  Serial.print(F(" dR=")); Serial.print(dr);
  Serial.print(F(" avgRPM_L=")); Serial.print(dl * scale, 2);
  Serial.print(F(" avgRPM_R=")); Serial.println(dr * scale, 2);
}

void handleCommand(char c) {
  if (c == '\r' || c == '\n') return;
  if (c >= 'a' && c <= 'z') c -= 'a' - 'A';
  if (c == 'S') {
    stopMotors(); moving = false; Serial.println(F("STOPPED")); return;
  }
  if (c == 'C') {
    int32_t l, r; snapshot(l, r);
    Serial.print(F("COUNTS L=")); Serial.print(l);
    Serial.print(F(" R=")); Serial.println(r); return;
  }
  if (moving) { Serial.println(F("BUSY")); return; }
  switch (c) {
    case 'F': startPulse(1, 1); break;
    case 'B': startPulse(-1, -1); break;
    case 'L': startPulse(0, 1); break;
    case 'R': startPulse(1, 0); break;
    case 'A': startPulse(-1, 1); break;
    case 'D': startPulse(1, -1); break;
    default: Serial.println(F("UNKNOWN")); break;
  }
}

void setup() {
  digitalWrite(L_PWM, LOW); digitalWrite(R_PWM, LOW);
  digitalWrite(L_DIR, LOW); digitalWrite(R_DIR, LOW);
  pinMode(L_PWM, OUTPUT); pinMode(R_PWM, OUTPUT);
  pinMode(L_DIR, OUTPUT); pinMode(R_DIR, OUTPUT);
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
  Serial.println(F("RPOD ENCODER BENCH V2 READY"));
  Serial.println(F("F B L R A D S C"));
}

void loop() {
  if (moving && millis() - startTime >= TEST_MS) finishPulse();
  // Limit processing per loop so motor pulse timing remains bounded.
  if (Serial.available()) handleCommand(Serial.read());
}
