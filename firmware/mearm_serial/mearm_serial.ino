/*
  MeArm serial control firmware for the PC vision/IK project.

  Wiring (confirmed on the current arm):
    base   -> pin 11
    fArm   -> pin 9    front arm / elbow
    rArm   -> pin 10   rear arm / shoulder
    claw   -> pin 6

  Serial: 9600 baud, newline-terminated commands.
    b90
    r90
    f90
    c90
    status / ?
    home / h       slow home to all joints 90 deg (5 deg/s), then stop
    start / s      run the built-in pose sequence
    stop  / p      freeze at the current angles
    reset / r      go to the home pose and stop

  Motion:
    Base: 0.5 degree per step, 100 ms between steps = 5 degrees/second.
    Shoulder (r) and elbow (f): 1.0 degree per step, 100 ms = 10 degrees/second.
    Uses writeMicroseconds so the 0.5 degree steps are possible.
    Claw: direct-write in manual mode; the original start demo moves it together
    with the other channels at 1 degree per 12 ms.
    The start demo reproduces the original Mearm1.ino: all four channels
    (including the claw) move 1 degree per 12 ms tick (~83 deg/s), with the
    same nine poses and 300 ms hold between poses.  reset uses the normal
    per-joint speeds.
    The separate home command is intentionally slow: all arm joints 5 deg/s.

  Replies:
    "OK"          after a manual joint movement completes
    "ERR ..."     if a command is outside the software limits or unknown

  The software limits below are conservative.  Verify them on the new arm
  before relying on them.
*/

#include <Servo.h>

Servo base, fArm, rArm, claw;

// Current positions.  These are targets, NOT encoder feedback.
float baseAngle = 90.0;
float fArmAngle = 90.0;
float rArmAngle = 90.0;
float clawAngle = 90.0;

// Targets used while the built-in sequence is running.
float targetBase = 90.0;
float targetF = 90.0;
float targetR = 90.0;
float targetClaw = 90.0;

// Every 100 ms: base moves 0.5 deg (5 deg/s); shoulder/elbow move 1.0 deg
// (10 deg/s).
const float BASE_STEP_DEG = 0.5;
const float ARM_STEP_DEG = 1.0;
// Slow automatic home (all arm joints): 0.5 deg / 100 ms = 5 deg/s.
const float HOME_STEP_DEG = 0.5;
const unsigned long STEP_DELAY_MS = 100;
const unsigned long HOLD_MS = 300;
// Original Mearm1.ino start-demo cadence (all four channels, including claw).
const float AUTO_STEP_DEG = 1.0;
const unsigned long AUTO_STEP_MS = 12;

// Standard servo PWM range.  Soft limits keep the arm away from the ends.
const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2500;

// Conservative software limits.
const int BASE_MIN = 10;
const int BASE_MAX = 170;
// Shoulder (大臂 / rArm) keeps the normal minimum; the user does not need a
// shoulder limit sweep.
const int SHOULDER_MIN = 45;
const int SHOULDER_MAX = 180;
// Elbow (小臂 / fArm) minimum lowered to 10 as requested on the new arm.
const int ELBOW_MIN = 10;
const int ELBOW_MAX = 120;
const int CLAW_MIN = 0;
const int CLAW_MAX = 120;

// Built-in demo sequence, copied from the original MeArm sketch.
// Order is {base, fArm/elbow, rArm/shoulder, claw}.
// Values below the current software limits are clamped when applied.
struct Pose {
  int b;
  int f;
  int r;
  int c;
};

const Pose seq[] = {
  { 90, 90, 90,   0},  // home
  { 90, 40, 90,   0},  // original step 1
  { 90, 40, 140,  0},  // original step 2
  { 90, 40, 140, 120}, // original step 3
  { 90, 40, 90, 120},  // original step 4
  {  0, 40, 90, 120},  // original step 5
  {  0, 40, 140, 120}, // original step 6
  {  0, 40, 140,   0}, // original step 7
  { 90, 90, 90,   0}   // original return home
};

const int SEQ_LEN = sizeof(seq) / sizeof(seq[0]);
int stepIndex = 0;  // current target pose index; 0 is home
bool autoRunning = false;
bool autoHolding = false;
unsigned long autoHoldStart = 0;
unsigned long lastStepTime = 0;

void writeAngle(Servo &servo, float angle) {
  if (angle < 0.0) angle = 0.0;
  if (angle > 180.0) angle = 180.0;
  int us = (int)(SERVO_MIN_US + angle * (SERVO_MAX_US - SERVO_MIN_US) / 180.0 + 0.5);
  servo.writeMicroseconds(us);
}

float clampFloat(float value, float low, float high) {
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

float absFloat(float value) {
  return value < 0.0 ? -value : value;
}

float stepToward(float current, float target, float stepDeg) {
  float diff = target - current;
  if (absFloat(diff) <= stepDeg) return target;
  return current + (diff > 0.0 ? stepDeg : -stepDeg);
}

bool reachedTarget() {
  return absFloat(baseAngle - targetBase) < 0.001 &&
         absFloat(fArmAngle - targetF) < 0.001 &&
         absFloat(rArmAngle - targetR) < 0.001 &&
         absFloat(clawAngle - targetClaw) < 0.001;
}

void applyTargetsFromPose(int index) {
  // The original start demo writes the sequence values directly (including
  // b=0 and claw=120) and moves all four channels together.
  targetBase = (float)seq[index].b;
  targetF = (float)seq[index].f;
  targetR = (float)seq[index].r;
  targetClaw = (float)seq[index].c;
}

void freezeNow() {
  targetBase = baseAngle;
  targetF = fArmAngle;
  targetR = rArmAngle;
  targetClaw = clawAngle;
  autoHolding = false;
}

void smoothMove(Servo &servo, float &currentAngle, int targetValue, float stepDeg) {
  targetValue = (int)clampFloat((float)targetValue, 0.0, 180.0);
  while (currentAngle != (float)targetValue) {
    currentAngle = stepToward(currentAngle, (float)targetValue, stepDeg);
    writeAngle(servo, currentAngle);
    delay(STEP_DELAY_MS);
  }
  currentAngle = (float)targetValue;
  writeAngle(servo, currentAngle);
}

void stepAuto() {
  unsigned long now = millis();
  if (now - lastStepTime >= AUTO_STEP_MS) {
    lastStepTime = now;
    baseAngle = stepToward(baseAngle, targetBase, AUTO_STEP_DEG);
    fArmAngle = stepToward(fArmAngle, targetF, AUTO_STEP_DEG);
    rArmAngle = stepToward(rArmAngle, targetR, AUTO_STEP_DEG);
    clawAngle = stepToward(clawAngle, targetClaw, AUTO_STEP_DEG);
    writeAngle(base, baseAngle);
    writeAngle(fArm, fArmAngle);
    writeAngle(rArm, rArmAngle);
    writeAngle(claw, clawAngle);
  }

  if (reachedTarget()) {
    if (!autoHolding) {
      autoHolding = true;
      autoHoldStart = millis();
    } else if (millis() - autoHoldStart >= HOLD_MS) {
      autoHolding = false;
      stepIndex++;
      if (stepIndex >= SEQ_LEN) stepIndex = 1;
      applyTargetsFromPose(stepIndex);
    }
  }
}

void moveAllToTargetsBlocking() {
  // Used by reset.  Same per-joint speeds as manual moves; claw is direct.
  clawAngle = targetClaw;
  writeAngle(claw, clawAngle);
  while (!reachedTarget()) {
    baseAngle = stepToward(baseAngle, targetBase, BASE_STEP_DEG);
    fArmAngle = stepToward(fArmAngle, targetF, ARM_STEP_DEG);
    rArmAngle = stepToward(rArmAngle, targetR, ARM_STEP_DEG);
    writeAngle(base, baseAngle);
    writeAngle(fArm, fArmAngle);
    writeAngle(rArm, rArmAngle);
    delay(STEP_DELAY_MS);
  }
}

void startAuto() {
  if (stepIndex == 0 || stepIndex == SEQ_LEN - 1) stepIndex = 1;
  applyTargetsFromPose(stepIndex);
  autoRunning = true;
  autoHolding = false;
  lastStepTime = millis();
  Serial.println(">> RUN");
}

void stopAuto() {
  autoRunning = false;
  freezeNow();
  Serial.println(">> STOP (freeze)");
}

void goHomeAndStop() {
  autoRunning = false;
  autoHolding = false;
  stepIndex = 0;
  targetBase = clampFloat((float)seq[0].b, BASE_MIN, BASE_MAX);
  targetF = clampFloat((float)seq[0].f, ELBOW_MIN, ELBOW_MAX);
  targetR = clampFloat((float)seq[0].r, SHOULDER_MIN, SHOULDER_MAX);
  targetClaw = clampFloat((float)seq[0].c, CLAW_MIN, CLAW_MAX);
  moveAllToTargetsBlocking();
  freezeNow();
  Serial.println(">> RESET to home and STOP");
}

void goHomeAll90Slow() {
  // PC-side automatic return after a pick: all four joints end at 90 deg,
  // with base/shoulder/elbow moving at the slow 5 deg/s rate.  The claw is
  // closed only after the arm has reached home, so a cube near the table is
  // not grabbed again while the arm is still low.
  autoRunning = false;
  autoHolding = false;
  stepIndex = 0;
  targetBase = 90.0;
  targetF = 90.0;
  targetR = 90.0;
  // Hold the claw at its current opening while the arm returns home.
  targetClaw = clawAngle;
  while (!reachedTarget()) {
    baseAngle = stepToward(baseAngle, targetBase, HOME_STEP_DEG);
    fArmAngle = stepToward(fArmAngle, targetF, HOME_STEP_DEG);
    rArmAngle = stepToward(rArmAngle, targetR, HOME_STEP_DEG);
    writeAngle(base, baseAngle);
    writeAngle(fArm, fArmAngle);
    writeAngle(rArm, rArmAngle);
    delay(STEP_DELAY_MS);
  }
  // Arm is home now: close the claw directly.
  targetClaw = 90.0;
  clawAngle = targetClaw;
  writeAngle(claw, clawAngle);
  freezeNow();
  Serial.println(">> HOME slow and STOP");
  Serial.println("OK");
}

void printStatus() {
  Serial.print("status b=");
  Serial.print(baseAngle, 1);
  Serial.print(" r=");
  Serial.print(rArmAngle, 1);
  Serial.print(" f=");
  Serial.print(fArmAngle, 1);
  Serial.print(" c=");
  Serial.println(clawAngle, 1);
}

bool inRange(const char joint, const int value) {
  switch (joint) {
    case 'b':
      return value >= BASE_MIN && value <= BASE_MAX;
    case 'r':
      return value >= SHOULDER_MIN && value <= SHOULDER_MAX;
    case 'f':
      return value >= ELBOW_MIN && value <= ELBOW_MAX;
    case 'c':
      return value >= CLAW_MIN && value <= CLAW_MAX;
    default:
      return false;
  }
}

void processManualJoint(const String &input) {
  if (input.length() < 2) {
    return;
  }

  char servoName = input.charAt(0);
  int value = input.substring(1).toInt();

  if (servoName != 'b' && servoName != 'r' && servoName != 'f' && servoName != 'c') {
    Serial.print("ERR unknown joint: ");
    Serial.println(servoName);
    return;
  }

  if (!inRange(servoName, value)) {
    Serial.print("ERR ");
    Serial.print(servoName);
    Serial.print(" out of range: ");
    Serial.println(value);
    return;
  }

  Serial.print("servoName = ");
  Serial.print(servoName);
  Serial.print(", angle = ");
  Serial.println(value);

  switch (servoName) {
    case 'b':
      smoothMove(base, baseAngle, value, BASE_STEP_DEG);
      targetBase = baseAngle;
      break;
    case 'r':
      smoothMove(rArm, rArmAngle, value, ARM_STEP_DEG);
      targetR = rArmAngle;
      break;
    case 'f':
      smoothMove(fArm, fArmAngle, value, ARM_STEP_DEG);
      targetF = fArmAngle;
      break;
    case 'c':
      // Claw is direct: no per-angle wait, no 0.5-degree stepping.
      clawAngle = clampFloat((float)value, CLAW_MIN, CLAW_MAX);
      targetClaw = clawAngle;
      writeAngle(claw, clawAngle);
      break;
  }

  Serial.println("OK");
}

void handleCommand(String input) {
  input.trim();
  input.toLowerCase();
  if (input.length() == 0) return;

  if (input == "status" || input == "?") {
    printStatus();
    return;
  }

  if (input == "start" || input == "s") {
    if (autoRunning) {
      Serial.println("ERR already running; send stop first");
    } else {
      startAuto();
    }
    return;
  }

  if (input == "stop" || input == "p") {
    stopAuto();
    return;
  }

  if (input == "reset" || input == "r") {
    goHomeAndStop();
    return;
  }

  if (input == "home" || input == "h") {
    goHomeAll90Slow();
    return;
  }

  if (autoRunning) {
    Serial.println("ERR auto sequence running; send stop first");
    return;
  }

  processManualJoint(input);
}

void setup() {
  base.attach(11);
  fArm.attach(9);
  rArm.attach(10);
  claw.attach(6);

  Serial.begin(9600);
  Serial.setTimeout(200);

  targetBase = baseAngle;
  targetF = fArmAngle;
  targetR = rArmAngle;
  targetClaw = clawAngle;

  writeAngle(base, baseAngle);
  writeAngle(fArm, fArmAngle);
  writeAngle(rArm, rArmAngle);
  writeAngle(claw, clawAngle);

  Serial.println("MeArm ready: base 5 deg/s, f/r 10 deg/s, b/r/f/c + angle, home/start/stop/reset, status");
}

void loop() {
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    handleCommand(input);
  }

  if (autoRunning) {
    stepAuto();
  }
}
