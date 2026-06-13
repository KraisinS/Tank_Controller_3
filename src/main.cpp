#include <Arduino.h>

// --- PIN ASSIGNMENTS ---
const int THROTTLE_PIN = 3; // FS-iA10B CH2 (throttle)
const int STEER_PIN = 2;    // FS-iA10B CH1 (steering)
const int TURBO_PIN = 4;    // FS-iA10B CH6 (switch/button)

const int PWM1 = 9;  const int DIR1 = 10; 
const int PWM2 = 11; const int DIR2 = 12; 

// Volatile variables are used for interrupts
volatile long pulse_start_T = 0;
volatile int throttle_val = 1500;
volatile long pulse_start_S = 0;
volatile int steer_val = 1500;
volatile long pulse_start_B = 0;
volatile int turbo_val = 1000;
volatile unsigned long last_valid_throttle_us = 0;
volatile unsigned long last_valid_steer_us = 0;
volatile unsigned long last_valid_turbo_us = 0;

// Interrupt Service Routine for Throttle (D2)
void readThrottle() {
  if (digitalRead(THROTTLE_PIN) == HIGH) {
    pulse_start_T = micros();
  } else {
    unsigned long pw = micros() - pulse_start_T;
    if (pw >= 900 && pw <= 2100) {
      throttle_val = (int)pw;
      last_valid_throttle_us = micros();
    }
  }
}

// Interrupt Service Routine for Steer (D3)
void readSteer() {
  if (digitalRead(STEER_PIN) == HIGH) {
    pulse_start_S = micros();
  } else {
    unsigned long pw = micros() - pulse_start_S;
    if (pw >= 900 && pw <= 2100) {
      steer_val = (int)pw;
      last_valid_steer_us = micros();
    }
  }
}

// Pin change interrupt for CH6 on D4 (PD4 / PCINT20)
ISR(PCINT2_vect) {
  if (digitalRead(TURBO_PIN) == HIGH) {
    pulse_start_B = micros();
  } else {
    unsigned long pw = micros() - pulse_start_B;
    if (pw >= 900 && pw <= 2100) {
      turbo_val = (int)pw;
      last_valid_turbo_us = micros();
    }
  }
}

void setup() {
  Serial.begin(115200);
  
  pinMode(THROTTLE_PIN, INPUT);
  pinMode(STEER_PIN, INPUT);
  pinMode(TURBO_PIN, INPUT);

  // Attach interrupts to pins 2 and 3
  attachInterrupt(digitalPinToInterrupt(THROTTLE_PIN), readThrottle, CHANGE);
  attachInterrupt(digitalPinToInterrupt(STEER_PIN), readSteer, CHANGE);

  // Enable pin-change interrupt on D4 for CH6.
  PCICR |= _BV(PCIE2);
  PCMSK2 |= _BV(PCINT20);
  
  pinMode(PWM1, OUTPUT); pinMode(DIR1, OUTPUT);
  pinMode(PWM2, OUTPUT); pinMode(DIR2, OUTPUT);

  // Start in a guaranteed stopped state.
  digitalWrite(DIR1, LOW);
  digitalWrite(DIR2, LOW);
  analogWrite(PWM1, 0);
  analogWrite(PWM2, 0);
  
  // Increase PWM frequency to reduce motor hum
  // For pins 9,10 (Timer1)
  TCCR1B = (TCCR1B & 0xF8) | 0x01;  // Increase frequency to 31.25 kHz
  // For pins 11,3 (Timer2) 
  TCCR2B = (TCCR2B & 0xF8) | 0x01;  // Increase frequency to 31.25 kHz
}

// --- ADD THIS TO THE TOP OF YOUR CODE ---
const int MAX_POWER = 220; // Cap at 220 out of 255 (~86% duty) for higher climb power
const int RAMP_RATE = 8;   // Faster ramp helps reach useful torque sooner on slopes
const int MIN_POWER = 65;  // Higher base torque to avoid bogging at low stick input
const int THROTTLE_DEADZONE = 20; // Wider deadzone to prevent center jump/creep
const int TURN_DEADZONE = 15;
const int START_BOOST_BAND = 60; // 0..this command ramps smoothly up to MIN_POWER
const int CRUISE_POWER = 130; // Normal driving cap for lower cruising speed

void loop() {
  // Store previous motor values (static = remembers value between loops)
  static int prevLeftMotor = 0;
  static int prevRightMotor = 0;

  int t;
  int s;
  int ch6;
  unsigned long lastT;
  unsigned long lastB;

  // Atomic snapshot of ISR-updated shared variables (AVR int/long are multi-byte).
  noInterrupts();
  t = throttle_val;
  s = steer_val;
  ch6 = turbo_val;
  lastT = last_valid_throttle_us;
  lastB = last_valid_turbo_us;
  interrupts();

  unsigned long now = micros();
  // rcSignalLost: only throttle timeout stops the tank (safety-critical).
  // Steering timeout is NOT included — receivers stop sending at extreme deflection,
  // which would falsely trigger rcLost every time the wheel is turned hard.
  bool rcSignalLost = (now - lastT > 500000UL);

  // Keep mapping bounded even if an out-of-range pulse slips through.
  t = constrain(t, 1000, 2000);
  s = constrain(s, 1000, 2000);

  // 1. Map sticks to your MAX_POWER instead of 255
  int speedVal = rcSignalLost ? 0 : map(t, 1000, 2000, -MAX_POWER, MAX_POWER);
  int turnVal = rcSignalLost ? 0 : map(s, 1000, 2000, -MAX_POWER, MAX_POWER);

  // 2. Deadzone (prevents creeping)
  if (abs(speedVal) < THROTTLE_DEADZONE) speedVal = 0;
  if (abs(turnVal) < TURN_DEADZONE) turnVal = 0;

  // Smooth throttle engagement: avoid a step jump from 0 straight to MIN_POWER.
  int absSpeed = abs(speedVal);
  if (absSpeed > 0) {
    if (absSpeed <= START_BOOST_BAND) {
      absSpeed = map(absSpeed, 1, START_BOOST_BAND, 0, MIN_POWER);
    } else {
      absSpeed = map(absSpeed, START_BOOST_BAND + 1, MAX_POWER, MIN_POWER + 1, MAX_POWER);
    }
    speedVal = (speedVal > 0) ? absSpeed : -absSpeed;
  }

  // CH6 on D4: turbo is only trusted while signal is fresh.
  bool turboSignalValid = (now - lastB <= 500000UL);
  bool turboMode = turboSignalValid && (ch6 >= 1500);
  int activePowerLimit = turboMode ? MAX_POWER : CRUISE_POWER;

  // 3. Mixing: 4-step inner wheel based on steering deflection from center (µs)
  //   Zone 0–124   → inner = 100% (nearly straight)
  //   Zone 125–424 → inner =  50% (wide band)
  //   Zone 425–449 → inner =  20%
  //   Zone 450–500 → inner =   0% (pivot, only at extreme end)
  int steerDeflect = abs(s - 1500);
  int innerPct;
  if      (steerDeflect < 125) innerPct = 100;
  else if (steerDeflect < 425) innerPct =  50;
  else if (steerDeflect < 450) innerPct =  20;
  else                          innerPct =   0;

  // CH2 speed gate: block 0% pivot when moving above 40% of current power limit.
  // This prevents jumping past 45% at speed — pivot only available when nearly stopped.
  int speedPct = (abs(speedVal) * 100) / max(1, activePowerLimit);
  if (innerPct == 0 && speedPct > 40) innerPct = 20;

  int absSpd   = abs(speedVal);
  // Cap outer wheel to the active power limit BEFORE computing inner %.
  // Without this, inner% is applied to the raw boosted speed (e.g. 207),
  // so 45% of 207 = 93 — which stays under the 100 cap and is never corrected.
  int outerSpd = min(absSpd, activePowerLimit);

  // Cruise-only outer wheel boost to compensate for reduced inner wheel:
  //   inner=50% → outer +25%,  inner=20% → outer +20%
  int outerBoostPct = 0;
  if (!turboMode) {
    if      (innerPct == 50) outerBoostPct = 50;
    else if (innerPct == 20) outerBoostPct = 50;
  }
  // Allow boosted outer to exceed cruise cap (up to MAX_POWER) — that's the point of the boost.
  int boostedOuter = constrain((outerSpd * (100 + outerBoostPct)) / 100, 0, MAX_POWER);

  int speedDir = (speedVal >= 0) ? 1 : -1;
  int targetLeftMotor, targetRightMotor;
  if (turnVal > 0) {
    // Turn right: left = outer (boosted), right = inner
    targetLeftMotor  = speedDir * boostedOuter;
    targetRightMotor = speedDir * ((outerSpd * innerPct) / 100);
  } else if (turnVal < 0) {
    // Turn left: right = outer (boosted), left = inner
    targetRightMotor = speedDir * boostedOuter;
    targetLeftMotor  = speedDir * ((outerSpd * innerPct) / 100);
  } else {
    targetLeftMotor  = speedVal;
    targetRightMotor = speedVal;
  }

  // 4. Final Constrain: allow outer boost to exceed cruise cap; straight driving still capped.
  int targetLimit = (outerBoostPct > 0) ? MAX_POWER : activePowerLimit;
  targetLeftMotor = constrain(targetLeftMotor, -targetLimit, targetLimit);
  targetRightMotor = constrain(targetRightMotor, -targetLimit, targetLimit);

  // 5. Gradual Ramp - Smoothly accelerate/decelerate motors
  int leftMotor = prevLeftMotor;
  int rightMotor = prevRightMotor;
  
  // Ramp left motor towards target
  if (leftMotor < targetLeftMotor) {
    leftMotor = min(leftMotor + RAMP_RATE, targetLeftMotor);
  } else if (leftMotor > targetLeftMotor) {
    leftMotor = max(leftMotor - RAMP_RATE, targetLeftMotor);
  }
  
  // Ramp right motor towards target
  if (rightMotor < targetRightMotor) {
    rightMotor = min(rightMotor + RAMP_RATE, targetRightMotor);
  } else if (rightMotor > targetRightMotor) {
    rightMotor = max(rightMotor - RAMP_RATE, targetRightMotor);
  }
  
  // Store current values for next loop
  prevLeftMotor = leftMotor;
  prevRightMotor = rightMotor;

  // 6. Command Cytron
  // Left/right wheel outputs are intentionally swapped to match wiring/mechanical orientation.
  digitalWrite(DIR1, rightMotor >= 0 ? LOW : HIGH);
  analogWrite(PWM1, abs(rightMotor));
  digitalWrite(DIR2, leftMotor >= 0 ? HIGH : LOW);
  analogWrite(PWM2, abs(leftMotor));

  // Debugging
  Serial.print("CH2:"); Serial.print(t);
  Serial.print(" CH1:"); Serial.print(s);
  Serial.print(" CH6:"); Serial.print(ch6);
  Serial.print(" inner%:"); Serial.print(innerPct);
  Serial.print(" rcLost:"); Serial.print(rcSignalLost ? "YES" : "NO");
  Serial.print(" L:"); Serial.print(leftMotor);
  Serial.print(" R:"); Serial.println(rightMotor);
  
  delay(20);
}

/*
void loop() {
  // Now we just use the values the interrupts are updating in the background
  int t = throttle_val;
  int s = steer_val;

  Serial.print("T: "); Serial.print(t);
  Serial.print(" | S: "); Serial.println(s);

  // Deadzone logic for safety
  int speedVal = map(t, 1000, 2000, -255, 255);
  int turnVal = map(s, 1000, 2000, -255, 255);

  if (abs(speedVal) < 20) speedVal = 0;
  if (abs(turnVal) < 20) turnVal = 0;

  int leftMotor = speedVal + turnVal;
  int rightMotor = speedVal - turnVal;

  leftMotor = constrain(leftMotor, -255, 255);
  rightMotor = constrain(rightMotor, -255, 255);

  digitalWrite(DIR1, leftMotor >= 0 ? HIGH : LOW);
  analogWrite(PWM1, abs(leftMotor));
  digitalWrite(DIR2, rightMotor >= 0 ? HIGH : LOW);
  analogWrite(PWM2, abs(rightMotor));

  delay(20); // Smooths out the Serial output
} */