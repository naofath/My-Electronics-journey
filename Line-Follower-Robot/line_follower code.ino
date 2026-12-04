#include <Servo.h>

// ===================== PIN CONFIGURATION (3 IR SENSORS) =====================
// Ultrasonic Sensor (HC-SR04)
const uint8_t TRIG_PIN       = 9;
const uint8_t ECHO_PIN       = 8;

// Servo Motor
const uint8_t SERVO_PIN      = 11;

// L298N Motor Driver (Speed Control Enabled)
const uint8_t ENA_PIN        = 3;   // Right Motor Speed (PWM)
const uint8_t ENB_PIN        = 5;   // Left Motor Speed (PWM)

// Right Motors: OUT1 (-), OUT2 (+)
const uint8_t IN1_PIN        = 10;
const uint8_t IN2_PIN        = 6;
// Left Motors: OUT3 (+), OUT4 (-)
const uint8_t IN3_PIN        = 7;
const uint8_t IN4_PIN        = 12;

// IR Line Sensors (Left, Center, Right)
const uint8_t IR_LEFT_PIN    = 2;   // Left IR OUT   -> D2
const uint8_t IR_CENTER_PIN  = 4;   // Center IR OUT -> D4
const uint8_t IR_RIGHT_PIN   = 13;  // Right IR OUT  -> D13

// ===================== TUNABLE PARAMETERS =====================
const bool INVERT_RIGHT_MOTOR = false;
const bool INVERT_LEFT_MOTOR  = false;
const bool BLACK_LINE_IS_HIGH = true; // কালো লাইনে সেন্সর LOW দিলে false করো

// Speed Settings (0 - 255) — নিয়ন্ত্রিত স্পিড
const uint8_t LINE_BASE_SPEED         = 105; // লাইন ধরে সোজা চলার স্পিড
const uint8_t LINE_GENTLE_OUTER_SPEED = 115; // হালকা বাঁকে বাইরের চাকার স্পিড
const uint8_t LINE_SHARP_OUTER_SPEED  = 125; // শার্প কর্নারে বাইরের চাকার স্পিড
const uint8_t LINE_SHARP_INNER_SPEED  = 75;  // শার্প কর্নারে ভেতরের চাকার রিভার্স স্পিড

const uint8_t BYPASS_DRIVE_SPEED      = 115; // ১০ সেমি ও ৪০ সেমি চলার স্পিড
const uint8_t BYPASS_TURN_SPEED       = 125; // ৯০ ডিগ্রি ঘোরার স্পিড (বেশি জোরে ঘুরবে না)
const uint8_t SEARCH_LINE_SPEED       = 90;  // লাইনে ফেরার সময় খোঁজার স্পিড
const uint8_t ALIGN_TURN_SPEED        = 115; // লাইন পাওয়ার পর সোজা হওয়ার স্পিড
const uint8_t BRAKE_SPEED             = 220;

// Obstacle Settings
const int OBSTACLE_DIST_CM               = 14; // কত সেমি দূরে অবস্ট্যাকল ধরবে
const int SEARCH_SAFETY_DIST_CM          = 8;  // লাইন খোঁজার সময় সামনে নতুন কিছু পড়লে থামবে
const int MAX_DISTANCE_CM                = 200;
const unsigned long LINE_ECHO_TIMEOUT_US = 8000UL;
const unsigned long SCAN_ECHO_TIMEOUT_US = 20000UL;
const unsigned long PING_INTERVAL_MS     = 50;

// Servo Angles
const int SERVO_CENTER_ANGLE = 90;
const int SERVO_LEFT_ANGLE   = 170;
const int SERVO_RIGHT_ANGLE  = 10;

// ===================== মেইন ক্যালিব্রেশন (খালি এই ৩টা টিউন করবা) =====================
const int TURN_90_MS                  = 320;  // ঠিক ৯০ ডিগ্রি ঘোরার সময়
const unsigned long MOVE_10CM_MS      = 350;  // ~১০ সেন্টিমিটার ডানে বা বামে সরার সময়
const unsigned long MOVE_40CM_MS      = 1400; // ~৪০ সেন্টিমিটার সোজা এগোনোর সময়

// অন্যান্য ছোট টাইমিং
const int SERVO_SHORT_SETTLE_MS       = 200;
const int SERVO_LONG_SETTLE_MS        = 350;
const int BRAKE_PULSE_MS              = 35;
const int STEP_PAUSE_MS               = 80;   // প্রতি ধাপের মাঝে ছোট বিরতি (জড়তা কাটানোর জন্য)
const int LINE_NUDGE_MS               = 90;   // লাইন ছোঁয়ার পর হালকা এগিয়ে অ্যালাইন শুরু
const int ALIGN_MIN_MS                = 120;
const int ALIGN_MAX_MS                = 420;
const unsigned long LINE_SEARCH_TIMEOUT_MS = 3000;

// ===================== STATE MACHINE & GLOBALS =====================
enum RobotState : uint8_t {
  STATE_LINE_FOLLOW,
  STATE_OBSTACLE_BYPASS,
  STATE_LOST_STOP
};

enum BypassSide : uint8_t {
  BYPASS_LEFT,
  BYPASS_RIGHT
};

Servo scannerServo;
RobotState currentState    = STATE_LINE_FOLLOW;
unsigned long lastPingTime = 0;
bool lostMessagePrinted    = false;
int8_t lastTurnDir         = 0;

// ===================== SENSOR HELPERS =====================
inline bool isLeftOnBlack() {
  return (digitalRead(IR_LEFT_PIN) == HIGH) == BLACK_LINE_IS_HIGH;
}

inline bool isCenterOnBlack() {
  return (digitalRead(IR_CENTER_PIN) == HIGH) == BLACK_LINE_IS_HIGH;
}

inline bool isRightOnBlack() {
  return (digitalRead(IR_RIGHT_PIN) == HIGH) == BLACK_LINE_IS_HIGH;
}

inline bool isAnyOnBlack() {
  return isLeftOnBlack() || isCenterOnBlack() || isRightOnBlack();
}

// ===================== MOTOR CONTROL =====================
void setRightMotor(int direction, uint8_t speed) {
  if (INVERT_RIGHT_MOTOR) {
    direction = -direction;
  }

  if (direction > 0) {
    digitalWrite(IN1_PIN, LOW);
    digitalWrite(IN2_PIN, HIGH);
    analogWrite(ENA_PIN, speed);
  } else if (direction < 0) {
    digitalWrite(IN1_PIN, HIGH);
    digitalWrite(IN2_PIN, LOW);
    analogWrite(ENA_PIN, speed);
  } else {
    digitalWrite(IN1_PIN, LOW);
    digitalWrite(IN2_PIN, LOW);
    analogWrite(ENA_PIN, 0);
  }
}

void setLeftMotor(int direction, uint8_t speed) {
  if (INVERT_LEFT_MOTOR) {
    direction = -direction;
  }

  if (direction > 0) {
    digitalWrite(IN3_PIN, HIGH);
    digitalWrite(IN4_PIN, LOW);
    analogWrite(ENB_PIN, speed);
  } else if (direction < 0) {
    digitalWrite(IN3_PIN, LOW);
    digitalWrite(IN4_PIN, HIGH);
    analogWrite(ENB_PIN, speed);
  } else {
    digitalWrite(IN3_PIN, LOW);
    digitalWrite(IN4_PIN, LOW);
    analogWrite(ENB_PIN, 0);
  }
}

void driveTank(int leftDir, uint8_t leftSpd, int rightDir, uint8_t rightSpd) {
  setLeftMotor(leftDir, leftSpd);
  setRightMotor(rightDir, rightSpd);
}

void moveForward(uint8_t speed) {
  driveTank(1, speed, 1, speed);
}

void stopMotors() {
  driveTank(0, 0, 0, 0);
}

void hardBrake() {
  driveTank(-1, BRAKE_SPEED, -1, BRAKE_SPEED);
  delay(BRAKE_PULSE_MS);
  stopMotors();
}

void moveForwardTimed(unsigned long durationMs, uint8_t speed) {
  moveForward(speed);
  delay(durationMs);
  stopMotors();
}

void turnLeftTimed(int durationMs, uint8_t speed) {
  driveTank(-1, speed, 1, speed);
  delay(durationMs);
  stopMotors();
}

void turnRightTimed(int durationMs, uint8_t speed) {
  driveTank(1, speed, -1, speed);
  delay(durationMs);
  stopMotors();
}

// ===================== ULTRASONIC MEASUREMENT =====================
int readRawDistanceCm(unsigned long timeoutUs) {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, timeoutUs);
  if (duration == 0) {
    return MAX_DISTANCE_CM;
  }

  int distanceCm = (int)(duration / 58UL);
  return (distanceCm > MAX_DISTANCE_CM) ? MAX_DISTANCE_CM : distanceCm;
}

int readFilteredDistanceCm() {
  int r1 = readRawDistanceCm(SCAN_ECHO_TIMEOUT_US);
  delay(12);
  int r2 = readRawDistanceCm(SCAN_ECHO_TIMEOUT_US);
  delay(12);
  int r3 = readRawDistanceCm(SCAN_ECHO_TIMEOUT_US);

  if (r1 > r2) { int t = r1; r1 = r2; r2 = t; }
  if (r2 > r3) { int t = r2; r2 = r3; r3 = t; }
  if (r1 > r2) { int t = r1; r1 = r2; r2 = t; }

  return r2;
}

// ===================== SERVO SCANNING =====================
void scanLeftAndRight(int &leftDist, int &rightDist) {
  scannerServo.write(SERVO_LEFT_ANGLE);
  delay(SERVO_SHORT_SETTLE_MS);
  leftDist = readFilteredDistanceCm();

  scannerServo.write(SERVO_RIGHT_ANGLE);
  delay(SERVO_LONG_SETTLE_MS);
  rightDist = readFilteredDistanceCm();

  scannerServo.write(SERVO_CENTER_ANGLE);
  delay(SERVO_SHORT_SETTLE_MS);

  Serial.print(F("Scan -> Left: "));
  Serial.print(leftDist);
  Serial.print(F(" cm | Right: "));
  Serial.print(rightDist);
  Serial.println(F(" cm"));
}

// ===================== 3-SENSOR LINE FOLLOWING CORE =====================
void followLineStep() {
  bool L = isLeftOnBlack();
  bool C = isCenterOnBlack();
  bool R = isRightOnBlack();

  if (!L && C && !R) {
    moveForward(LINE_BASE_SPEED);
    lastTurnDir = 0;
  }
  else if (L && C && !R) {
    driveTank(0, 0, 1, LINE_GENTLE_OUTER_SPEED);
    lastTurnDir = -1;
  }
  else if (L && !C && !R) {
    driveTank(-1, LINE_SHARP_INNER_SPEED, 1, LINE_SHARP_OUTER_SPEED);
    lastTurnDir = -1;
  }
  else if (!L && C && R) {
    driveTank(1, LINE_GENTLE_OUTER_SPEED, 0, 0);
    lastTurnDir = 1;
  }
  else if (!L && !C && R) {
    driveTank(1, LINE_SHARP_OUTER_SPEED, -1, LINE_SHARP_INNER_SPEED);
    lastTurnDir = 1;
  }
  else if (L && C && R) {
    moveForward((LINE_BASE_SPEED * 3) / 4);
  }
  else if (!L && !C && !R) {
    if (lastTurnDir < 0) {
      driveTank(-1, LINE_SHARP_INNER_SPEED, 1, LINE_SHARP_OUTER_SPEED);
    } else if (lastTurnDir > 0) {
      driveTank(1, LINE_SHARP_OUTER_SPEED, -1, LINE_SHARP_INNER_SPEED);
    } else {
      moveForward(SEARCH_LINE_SPEED);
    }
  }
  else {
    moveForward(SEARCH_LINE_SPEED);
  }
}

// ===================== LINE RE-ALIGNMENT =====================
void alignBackOntoLine(BypassSide side) {
  stopMotors();
  delay(40);

  // হালকা এগিয়ে এসে মূল ট্র্যাক বরাবর ঘুরবে
  moveForwardTimed(LINE_NUDGE_MS, SEARCH_LINE_SPEED);
  delay(40);

  unsigned long alignStart = millis();
  if (side == BYPASS_LEFT) {
    // বাম দিক থেকে ফিরে আসলে বামে ঘুরে সোজা হবে
    driveTank(-1, ALIGN_TURN_SPEED, 1, ALIGN_TURN_SPEED);
  } else {
    // ডান দিক থেকে ফিরে আসলে ডানে ঘুরে সোজা হবে
    driveTank(1, ALIGN_TURN_SPEED, -1, ALIGN_TURN_SPEED);
  }

  while (millis() - alignStart < ALIGN_MAX_MS) {
    if ((millis() - alignStart >= ALIGN_MIN_MS) && isCenterOnBlack()) {
      break;
    }
  }

  stopMotors();
  delay(40);

  if (isCenterOnBlack()) {
    lastTurnDir = 0;
  } else {
    lastTurnDir = (side == BYPASS_LEFT) ? -1 : 1;
  }
}

// ===================== FIXED 10CM -> 40CM -> RETURN BYPASS =====================
bool executeObstacleBypass() {
  // কোনো রিভার্স নেই — সরাসরি থেমে স্ক্যান করবে
  hardBrake();
  delay(STEP_PAUSE_MS);

  // ধাপ ১: কোন পাশ ফাঁকা আছে তা দেখে নেওয়া
  int leftDist = 0, rightDist = 0;
  scanLeftAndRight(leftDist, rightDist);

  if (leftDist <= OBSTACLE_DIST_CM && rightDist <= OBSTACLE_DIST_CM) {
    Serial.println(F("Both sides blocked -> Stop"));
    return false;
  }

  BypassSide side = (leftDist >= rightDist) ? BYPASS_LEFT : BYPASS_RIGHT;
  Serial.println((side == BYPASS_LEFT) ? F("Going LEFT 10cm") : F("Going RIGHT 10cm"));

  // ধাপ ২: ফাঁকা দিকে ৯০ ডিগ্রি ঘুরে ~১০ সেমি সরে আসা
  if (side == BYPASS_LEFT) {
    turnLeftTimed(TURN_90_MS, BYPASS_TURN_SPEED);
  } else {
    turnRightTimed(TURN_90_MS, BYPASS_TURN_SPEED);
  }
  delay(STEP_PAUSE_MS);

  moveForwardTimed(MOVE_10CM_MS, BYPASS_DRIVE_SPEED);
  delay(STEP_PAUSE_MS);

  // ধাপ ৩: ট্র্যাকের সমান্তরালে ঘুরে ~৪০ সেমি সোজা এগিয়ে যাওয়া
  Serial.println(F("Going straight 40cm..."));
  if (side == BYPASS_LEFT) {
    turnRightTimed(TURN_90_MS, BYPASS_TURN_SPEED);
  } else {
    turnLeftTimed(TURN_90_MS, BYPASS_TURN_SPEED);
  }
  delay(STEP_PAUSE_MS);

  moveForwardTimed(MOVE_40CM_MS, BYPASS_DRIVE_SPEED);
  delay(STEP_PAUSE_MS);

  // ধাপ ৪: নিজ ট্র্যাকের দিকে ৯০ ডিগ্রি ঘুরে কালো লাইন খুঁজে নেওয়া
  Serial.println(F("Returning to black line..."));
  if (side == BYPASS_LEFT) {
    turnRightTimed(TURN_90_MS, BYPASS_TURN_SPEED);
  } else {
    turnLeftTimed(TURN_90_MS, BYPASS_TURN_SPEED);
  }
  delay(STEP_PAUSE_MS);

  moveForward(SEARCH_LINE_SPEED);
  unsigned long searchStart = millis();
  unsigned long lastSafetyPing = millis();

  while (millis() - searchStart < LINE_SEARCH_TIMEOUT_MS) {
    if (isAnyOnBlack()) {
      Serial.println(F("Black line found! Aligning..."));
      alignBackOntoLine(side);
      return true;
    }

    if ((millis() - searchStart > 250) && (millis() - lastSafetyPing >= 80)) {
      lastSafetyPing = millis();
      if (readRawDistanceCm(LINE_ECHO_TIMEOUT_US) <= SEARCH_SAFETY_DIST_CM) {
        hardBrake();
        Serial.println(F("Obstacle in return path!"));
        return false;
      }
    }
  }

  stopMotors();
  Serial.println(F("Timeout: Black line not found."));
  return false;
}

// ===================== SETUP & MAIN LOOP =====================
void setup() {
  Serial.begin(115200);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  pinMode(ENA_PIN, OUTPUT);
  pinMode(ENB_PIN, OUTPUT);
  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  pinMode(IN3_PIN, OUTPUT);
  pinMode(IN4_PIN, OUTPUT);

  pinMode(IR_LEFT_PIN, INPUT);
  pinMode(IR_CENTER_PIN, INPUT);
  pinMode(IR_RIGHT_PIN, INPUT);

  stopMotors();

  scannerServo.attach(SERVO_PIN);
  scannerServo.write(SERVO_CENTER_ANGLE);
  delay(400);

  Serial.println(F("Ready: 10cm Side -> 40cm Forward -> Back to Line!"));
}

void loop() {
  switch (currentState) {
    case STATE_LINE_FOLLOW: {
      followLineStep();

      unsigned long now = millis();
      if (now - lastPingTime >= PING_INTERVAL_MS) {
        lastPingTime = now;
        int frontDist = readRawDistanceCm(LINE_ECHO_TIMEOUT_US);

        if (frontDist <= OBSTACLE_DIST_CM) {
          stopMotors();
          delay(15);
          int confirmDist = readRawDistanceCm(LINE_ECHO_TIMEOUT_US);

          if (confirmDist <= OBSTACLE_DIST_CM) {
            Serial.print(F("Obstacle at: "));
            Serial.print(confirmDist);
            Serial.println(F(" cm"));
            currentState = STATE_OBSTACLE_BYPASS;
          }
        }
      }
      break;
    }

    case STATE_OBSTACLE_BYPASS: {
      bool recovered = executeObstacleBypass();
      if (recovered) {
        currentState = STATE_LINE_FOLLOW;
        lastPingTime = millis();
      } else {
        lostMessagePrinted = false;
        currentState = STATE_LOST_STOP;
      }
      break;
    }

    case STATE_LOST_STOP: {
      stopMotors();
      if (!lostMessagePrinted) {
        Serial.println(F("Stopped. Put on black line to resume."));
        lostMessagePrinted = true;
      }

      if (isAnyOnBlack()) {
        delay(500);
        Serial.println(F("Resuming!"));
        lastTurnDir = 0;
        currentState = STATE_LINE_FOLLOW;
        lastPingTime = millis();
      }
      break;
    }
  }
}
