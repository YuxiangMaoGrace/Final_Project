#include <Servo.h>

// =========================
// Pin definitions
// =========================
const int LDR1_PIN = A0;   // top-left
const int LDR2_PIN = A1;   // top-right
const int LDR3_PIN = A2;   // bottom-left
const int LDR4_PIN = A3;   // bottom-right

const int SERVO1_PIN = 47;
const int SERVO2_PIN = 46;

const int STEP_PIN = 48;
const int DIR_PIN  = 49;

// =========================
// Full-step only
// MS1 / MS2 / MS3 are all tied to GND
// =========================
const int MICROSTEP_FACTOR = 1;

// =========================
// LDR reference values
// These are used for normalization
// =========================
const float REF1 = 440.0;
const float REF2 = 440.0;
const float REF3 = 995.0;
const float REF4 = 995.0;

// =========================
// Compensation factors
// Used to balance top and bottom sensors
// =========================
const float TOP_COMP    = 1.25;
const float BOTTOM_COMP = 1.00;

// =========================
// EMA filter parameter
// Larger alpha = faster response, less smoothing
// Smaller alpha = slower response, more smoothing
// =========================
const float ALPHA = 0.1;

// =========================
// Deadband values
// Horizontal deadband is larger to reduce
// stepper oscillation in full-step mode
// =========================
const float H_DEADBAND = 0.12;
const float V_DEADBAND = 0.04;

// =========================
// Stepper parameters
// Assumption: 180 degrees = 100 full steps
// So 1 step = 1.8 degrees
// =========================
const long MAX_STEPS_180 = 100L;
const float AZIMUTH_DEG_PER_STEP = 180.0 / 100.0;   // 1.8 deg/step

// Step interval settings
// Larger number = slower and smoother
const unsigned long STEP_INTERVAL_NEAR = 140000UL;   // 140 ms/step
const unsigned long STEP_INTERVAL_FAR  =  80000UL;   // 80 ms/step

// Threshold to switch between near and far speed
const float H_THRESH_FAR = 0.55;

// Require several consistent readings before moving
const int STEP_CONFIRM_COUNT = 7;
int stepConfirmCnt = 0;
bool stepConfirmDir = true;

// Cooldown after direction change to reduce jitter
const unsigned long DIRECTION_CHANGE_COOLDOWN_US = 250000UL; // 250 ms
bool lastStepDir = true;
unsigned long lastDirectionChangeUs = 0;

// Non-blocking pulse width for A4988 STEP pin
const unsigned long STEP_PULSE_HIGH_US = 4;

// Stepper state machine states
enum StepState { STEP_IDLE, STEP_PULSE_HIGH, STEP_PULSE_LOW };
StepState stepState = STEP_IDLE;
unsigned long stepPulseStartUs = 0;
bool pendingStepDir = true;

// Current step interval
unsigned long currentStepInterval = STEP_INTERVAL_NEAR;

// Current stepper position relative to home
long stepperPos = 0;

// =========================
// Servo parameters
// Two servos always move together
// =========================
const unsigned long SERVO_UPDATE_MS = 23;

const int SERVO_US_MIN   = 700;
const int SERVO_US_MAX   = 2200;
const int SERVO_US_START = 1500;

// Servo control increments
const int SERVO_US_STEP_SMALL = 2;
const int SERVO_US_STEP_BIG   = 6;
const int SERVO_US_MOVE_STEP  = 3;

// Current and target servo pulse width
int servoUs       = SERVO_US_START;
int targetServoUs = SERVO_US_START;

// =========================
// Elevation angle conversion
// Assumption:
// 1000 us -> 0 deg
// 1500 us -> 90 deg
// 2000 us -> 180 deg
// Change angle is measured relative to start position
// =========================
const float SERVO_DEG_PER_US = 180.0 / 1000.0;   // 0.18 deg/us

// =========================
// Reset / homing parameters
// =========================
const bool HOME_DIR = false;
const int  HOME_STEPS = 400;
const bool ENABLE_STEPPER_HOME_ON_RESET = true;

// =========================
// Global objects and states
// =========================
Servo servo1;
Servo servo2;

// Filtered LDR values
float f1, f2, f3, f4;

// Vertical bias after calibration
float vBias = 0.0;

// Timing variables
unsigned long lastStepperUs = 0;
unsigned long lastServoMs   = 0;
unsigned long lastPrintMs   = 0;

// =========================
// Helper functions
// =========================

// Exponential moving average filter
float ema(float prev, float now, float alpha) {
  return prev + alpha * (now - prev);
}

// Normalize raw LDR value by reference
float normalizeValue(float raw, float ref) {
  if (ref <= 0.0) return 0.0;
  float n = raw / ref;
  if (n < 0.0) n = 0.0;
  return n;
}

// Clamp integer value to a range
int clampInt(int x, int lo, int hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

// Check whether stepper is allowed to move
bool canStepInDirection(bool dirCW) {
  if (dirCW) return stepperPos < MAX_STEPS_180;
  else       return stepperPos > -MAX_STEPS_180;
}

// Request one step; actual pulse is completed by state machine
void requestStep(bool dirCW) {
  if (stepState != STEP_IDLE) return;

  pendingStepDir = dirCW;
  digitalWrite(DIR_PIN, dirCW ? HIGH : LOW);
  digitalWrite(STEP_PIN, HIGH);
  stepPulseStartUs = micros();
  stepState = STEP_PULSE_HIGH;

  if (dirCW) stepperPos++;
  else       stepperPos--;
}

// Non-blocking stepper pulse state machine
void updateStepperStateMachine() {
  if (stepState == STEP_IDLE) return;

  unsigned long now = micros();

  if (stepState == STEP_PULSE_HIGH) {
    if (now - stepPulseStartUs >= STEP_PULSE_HIGH_US) {
      digitalWrite(STEP_PIN, LOW);
      stepPulseStartUs = now;
      stepState = STEP_PULSE_LOW;
    }
  }
  else if (stepState == STEP_PULSE_LOW) {
    if (now - stepPulseStartUs >= STEP_PULSE_HIGH_US) {
      stepState = STEP_IDLE;
    }
  }
}

// Write the same pulse width to both servos
void writeBothServosUs(int usVal) {
  servo1.writeMicroseconds(usVal);
  servo2.writeMicroseconds(usVal);
}

// Home the stepper by moving a fixed number of steps
void homeStepperByFixedSteps() {
  if (!ENABLE_STEPPER_HOME_ON_RESET) return;

  for (int i = 0; i < HOME_STEPS; i++) {
    digitalWrite(DIR_PIN, HOME_DIR ? HIGH : LOW);
    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(4);
    digitalWrite(STEP_PIN, LOW);
    delayMicroseconds(1200);   // slow homing for stability
  }

  stepperPos = 0;
  lastStepDir = HOME_DIR;
}

// Smoothly move servos back to the start position
void moveServosToStartSmooth() {
  while (abs(servoUs - SERVO_US_START) > 3) {
    if (servoUs < SERVO_US_START) {
      servoUs += 6;
      if (servoUs > SERVO_US_START) servoUs = SERVO_US_START;
    } else {
      servoUs -= 6;
      if (servoUs < SERVO_US_START) servoUs = SERVO_US_START;
    }
    writeBothServosUs(servoUs);
    delay(20);
  }

  servoUs       = SERVO_US_START;
  targetServoUs = SERVO_US_START;
  writeBothServosUs(servoUs);
}

// Move the system to initial position after reset
void goToInitialPositionOnReset() {
  moveServosToStartSmooth();
  homeStepperByFixedSteps();
}

// Calibrate vertical bias at startup
float calibrateVerticalBias() {
  const int N = 250;
  float sumBias = 0.0;

  for (int i = 0; i < N; i++) {
    float r1 = analogRead(LDR1_PIN);
    float r2 = analogRead(LDR2_PIN);
    float r3 = analogRead(LDR3_PIN);
    float r4 = analogRead(LDR4_PIN);

    float n1 = normalizeValue(r1, REF1);
    float n2 = normalizeValue(r2, REF2);
    float n3 = normalizeValue(r3, REF3);
    float n4 = normalizeValue(r4, REF4);

    sumBias += TOP_COMP * (n1 + n2) - BOTTOM_COMP * (n3 + n4);
    delay(4);
  }

  return sumBias / N;
}

// Convert stepper position to azimuth angle change
float getAzimuthChangeDeg() {
  return stepperPos * AZIMUTH_DEG_PER_STEP;
}

// Convert servo pulse width to elevation angle change
float getElevationChangeDeg() {
  return (servoUs - SERVO_US_START) * SERVO_DEG_PER_US;
}

// =========================
// Setup
// =========================
void setup() {
  Serial.begin(9600);

  // Attach both servos
  servo1.attach(SERVO1_PIN);
  servo2.attach(SERVO2_PIN);

  // Configure stepper pins
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN,  OUTPUT);

  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN,  LOW);

  // Move system to initial position
  goToInitialPositionOnReset();

  // Initialize filter values with first ADC readings
  f1 = analogRead(LDR1_PIN);
  f2 = analogRead(LDR2_PIN);
  f3 = analogRead(LDR3_PIN);
  f4 = analogRead(LDR4_PIN);

  delay(400);

  // Calibrate vertical bias
  vBias = calibrateVerticalBias();

  Serial.println("System started.");
  Serial.print("Vertical bias calibrated: ");
  Serial.println(vBias, 4);
}

// =========================
// Main loop
// =========================
void loop() {
  unsigned long nowUs = micros();
  unsigned long nowMs = nowUs / 1000UL;

  // -------------------------
  // 1) Update stepper state machine
  // -------------------------
  updateStepperStateMachine();

  // -------------------------
  // 2) Read and filter LDR signals
  // -------------------------
  f1 = ema(f1, (float)analogRead(LDR1_PIN), ALPHA);
  f2 = ema(f2, (float)analogRead(LDR2_PIN), ALPHA);
  f3 = ema(f3, (float)analogRead(LDR3_PIN), ALPHA);
  f4 = ema(f4, (float)analogRead(LDR4_PIN), ALPHA);

  // Normalized LDR values
  float n1 = normalizeValue(f1, REF1);
  float n2 = normalizeValue(f2, REF2);
  float n3 = normalizeValue(f3, REF3);
  float n4 = normalizeValue(f4, REF4);

  // Horizontal and vertical sums
  float leftSum   = n1 + n3;
  float rightSum  = n2 + n4;
  float topSum    = TOP_COMP    * (n1 + n2);
  float bottomSum = BOTTOM_COMP * (n3 + n4);

  // Tracking errors
  float hError = leftSum  - rightSum;
  float vError = (topSum - bottomSum) - vBias;

  // -------------------------
  // 3) Horizontal control -> stepper (azimuth)
  // -------------------------
  float absH = abs(hError);

  if (absH > H_THRESH_FAR) currentStepInterval = STEP_INTERVAL_FAR;
  else                     currentStepInterval = STEP_INTERVAL_NEAR;

  if (hError > H_DEADBAND) {
    if (stepConfirmDir == true) stepConfirmCnt++;
    else {
      stepConfirmDir = true;
      stepConfirmCnt = 1;
    }
  }
  else if (hError < -H_DEADBAND) {
    if (stepConfirmDir == false) stepConfirmCnt++;
    else {
      stepConfirmDir = false;
      stepConfirmCnt = 1;
    }
  }
  else {
    stepConfirmCnt = 0;
  }

  if (nowUs - lastStepperUs >= currentStepInterval) {
    lastStepperUs = nowUs;

    if (stepConfirmCnt >= STEP_CONFIRM_COUNT) {
      bool desiredDir = stepConfirmDir;

      bool directionChanged = (desiredDir != lastStepDir);
      bool cooldownOk = (nowUs - lastDirectionChangeUs >= DIRECTION_CHANGE_COOLDOWN_US);

      if (!directionChanged || cooldownOk) {
        if (canStepInDirection(desiredDir)) {
          requestStep(desiredDir);

          if (directionChanged) {
            lastDirectionChangeUs = nowUs;
            lastStepDir = desiredDir;
          }
        }
      }

      stepConfirmCnt = 0;
    }
  }

  // -------------------------
  // 4) Vertical control -> servos (elevation)
  // -------------------------
  if (nowMs - lastServoMs >= SERVO_UPDATE_MS) {
    lastServoMs = nowMs;

    if (vError > V_DEADBAND) {
      targetServoUs -= (vError > 0.20) ? SERVO_US_STEP_BIG : SERVO_US_STEP_SMALL;
    }
    else if (vError < -V_DEADBAND) {
      targetServoUs += (vError < -0.20) ? SERVO_US_STEP_BIG : SERVO_US_STEP_SMALL;
    }

    targetServoUs = clampInt(targetServoUs, SERVO_US_MIN, SERVO_US_MAX);

    if (servoUs < targetServoUs) {
      servoUs += SERVO_US_MOVE_STEP;
      if (servoUs > targetServoUs) servoUs = targetServoUs;
    }
    else if (servoUs > targetServoUs) {
      servoUs -= SERVO_US_MOVE_STEP;
      if (servoUs < targetServoUs) servoUs = targetServoUs;
    }

    writeBothServosUs(servoUs);
  }

  // -------------------------
  // 5) Serial monitor output
  // Print normalized LDR values only
  // -------------------------
  if (nowMs - lastPrintMs >= 200) {
    lastPrintMs = nowMs;

    float azimuthChangeDeg   = getAzimuthChangeDeg();
    float elevationChangeDeg = getElevationChangeDeg();

    Serial.print("LDR1:");
    Serial.print((int)f1);
    Serial.print("  LDR2:");
    Serial.print((int)f2);
    Serial.print("  LDR3:");
    Serial.print((int)f3);
    Serial.print("  LDR4:");
    Serial.print((int)f4);

    Serial.print("  AzimuthChange(deg):");
    Serial.print(azimuthChangeDeg, 2);

    Serial.print("  ElevationChange(deg):");
    Serial.println(elevationChangeDeg, 2);
  }
}