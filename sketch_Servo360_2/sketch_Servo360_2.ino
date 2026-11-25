
#include <Servo.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

Servo servoRight;
Servo servoLeft;

//Motorconnections
constexpr int pinFeedbackLeft = 2;
constexpr int pinFeedbackRight = 4;
constexpr int pinControlLeft = 3;
constexpr int pinControlRight = 5;

int turnRightServoR = 1550, turnRightServoL = 1546;
int turnLeftServoR = 1455, turnLeftServoL = 1459;
int speedStop = 1505;
int speedForwardRight = 1454, speedForwardLeft = 1545;
int speedBackwardRight = 1551, speedBackwardLeft = 1445;

// Encoder and odometry
unsigned long highRight = 0, highLeft = 0;
unsigned long lowRight = 0, lowLeft = 0;
unsigned long cycleTimeRight, cycleTimeLeft;
double dutyCycleRight = 0.0, dutyCycleLeft = 0.0;
double thetaRight = 0.0, thetaLeft = 0.0;
double thetaRightP = 0.0, thetaLeftP = 0.0;
double deltaThetaRight = 0.0, deltaThetaLeft = 0.0;
double totalThetaRight = 0.0, totalThetaLeft = 0.0;

double wheelDiameter = 6.6, wheelBase = 10.25;
double wheelPerimeter = 3.14159 * wheelDiameter;
double distanceRight = 0.0, distanceLeft = 0.0;

// Straight PID controller
const double Kp_gyro = 1.8;
const double Ki_gyro = 0.25;
const double Kd_gyro = 0.4;
const int maxImuCor = 9;
const double gyroFilterTime = 0.06;
const double maxIntegralCor = 4.0;
const double targetYaw = 0.0;
double gyroIntegral = 0.0;
int PcontrolRight = 0, PcontrolLeft = 0;

// Turning PD controller
const double Kp_turn = 0.045;
const double Kd_turn = 0.014;
const double Kp_turnEncoder = 0.15;
const double turnTolerance = 0.8;
const double turnRateTolerance = 3.0;
const double minTurnScale = 0.65;
const int maxTurnBalanceCor = 8;
const unsigned long turnSettlingTime = 250;

// IMU
double currentGyroZ = 0.0;
double gyroYaw = 0.0;
double gyroBias = 0.0;
double gyroRate = 0.0;
unsigned long lastImuTime = 0;
bool imuValid = false;
bool gyroGap = false;
bool gyroTracking = false;
bool straightControlActive = false;
const char* gyroGapReason = "NONE";

// Safety limits
const double maxGyroRate = 250.0;
const unsigned long IMU_TIMEOUT_MS = 500;
const unsigned long GYRO_TIMEOUT_MS = 150;
const unsigned long ENCODER_TIMEOUT_US = 3000;
const unsigned long MOVE_TIMEOUT_MS = 90000;
const unsigned long TURN_TIMEOUT_MS = 20000;

//Serial packet handling
char imuBuffer[40];
byte imuIndex = 0;
bool imuReceiving = false;
bool imuOverflow = false;
char commandBuffer[32];
byte commandCount = 0;
bool stopRequested = false;
bool encoderValid = true;

void calculateThetaRight();
void calculateThetaLeft();
void updateOdometry();
void resetMovementTotals();
void move(double distance, int speedR, int speedL, int dir, bool controller);
void printInfos();
void setGyroGap(const char* reason);
void readSerial();
void processImuPacket();
void updateGyro(double gyro, double dt);
void IMUcontroller(double dt);
bool imuFresh();
bool gyroHealthy();
bool calibrateGyroBias();
void motorsStop();

void setup() {
  Serial.begin(9600);
  pinMode(pinFeedbackRight, INPUT);
  pinMode(pinFeedbackLeft, INPUT);
  calculateThetaRight();
  calculateThetaLeft();
  thetaRightP = thetaRight;
  thetaLeftP = thetaLeft;
}

void loop() {
  readSerial();

  if (stopRequested) {
    commandCount = 0;
    motorsStop();
    stopRequested = false;
    return;
  }

  if (commandCount == 0) return;

  char keyCommand = commandBuffer[0];
  commandCount--;
  memmove(commandBuffer, commandBuffer + 1, commandCount);

  switch (keyCommand) {
    case 'f':
      move(200.0, speedForwardRight, speedForwardLeft, 1, true);
      break;
    case 'b':
      move(40.0, speedBackwardRight, speedBackwardLeft, -1, true);
      break;
    case 'q': {
      move(200.0, speedForwardRight, speedForwardLeft, 1, true);
      unsigned long waitStart = millis();

      while (millis() - waitStart < 1000 && !stopRequested) {
        readSerial();
        delay(5);
      }

      if (!stopRequested) {
        move(200.0, speedBackwardRight, speedBackwardLeft, -1, true);
      }
      break;
    }

    case 'r':
      move(90.0, turnRightServoR, turnRightServoL, 2, true);
      break;
    case 'l':
      for (int i = 0; i < 6 && !stopRequested; i++) {
        move(50.0, speedForwardRight, speedForwardLeft, 1, true);
        move(60.0, turnRightServoR, turnRightServoL, 2, true);
      }
      break;

    case 'h':
      for (int i = 0; i < 6 && !stopRequested; i++) {
        move(50.0, speedForwardRight, speedForwardLeft, 1, true);
        move(60.0, turnLeftServoR, turnLeftServoL, -2, true);
      }
      break;
    case 'e': {
      move(40.0, speedForwardRight, speedForwardLeft, 1, true);
      move(135.0, turnLeftServoR, turnLeftServoL, -2, true);
      move(56.5, speedForwardRight, speedForwardLeft, 1, true);
      move(135.0, turnRightServoR, turnRightServoL, 2, true);
      move(40.0, speedForwardRight, speedForwardLeft, 1, true);
      move(135.0, turnRightServoR, turnRightServoL, 2, true);
      move(56.5, speedForwardRight, speedForwardLeft, 1, true);
      move(135.0, turnLeftServoR, turnLeftServoL, -2, true);

      unsigned long waitStart = millis();

      while (millis() - waitStart < 1000 && !stopRequested) {
        readSerial();
        delay(5);
      }
      for (int i = 0; i < 4 && !stopRequested; i++) {
        move(40.0, speedForwardRight, speedForwardLeft, 1, true);
        move(90.0, turnLeftServoR, turnLeftServoL, -2, true);
      }
      break;
    }
  }
}

void readSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == 's') {
      stopRequested = true;
      commandCount = 0;
      imuReceiving = false;
      imuIndex = 0;
      imuOverflow = false;

      if (servoRight.attached()) {
        servoRight.writeMicroseconds(speedStop);
      }
      if (servoLeft.attached()) {
        servoLeft.writeMicroseconds(speedStop);
      }
      continue;
    }

    if (c == 'I') {
      imuReceiving = true;
      imuIndex = 0;
      imuOverflow = false;
      continue;
    }

    if (imuReceiving) {
      if (c == '\n' || c == '\r') {
        if (!imuOverflow && imuIndex > 0) {
          imuBuffer[imuIndex] = '\0';
          processImuPacket();
        }

        imuReceiving = false;
        imuIndex = 0;
        imuOverflow = false;
      } else {
        if (c == ',' && imuIndex == 0) continue;

        if (imuIndex < sizeof(imuBuffer) - 1) {
          imuBuffer[imuIndex++] = c;
        } else {
          imuOverflow = true;
        }
      }
      continue;
    }

    if (!stopRequested &&
        (c == 'f' || c == 'b' || c == 'q' ||
         c == 'r' || c == 'l' || c == 'e' || c == 'h')) {
      if (commandCount < sizeof(commandBuffer)) {
        commandBuffer[commandCount++] = c;
      }
    }
  }
}

void processImuPacket(){
  char* comma = strchr(imuBuffer, ',');
  if(comma == NULL) return;

  *comma = '\0';
  char* endYaw;
  char* endGyro;

  strtod(imuBuffer, &endYaw);
  double gyro = strtod(comma + 1, &endGyro);

  if (endYaw == imuBuffer || *endYaw != '\0' ||
      endGyro == comma + 1 || *endGyro != '\0') {
    return;
  }

  if (!isfinite(gyro) || fabs(gyro) > maxGyroRate) return;

  unsigned long now = millis();

  if (gyroTracking && imuValid && !gyroGap) {
    double dt = (now - lastImuTime) / 1000.0;

    if (dt > 0.0 && dt <= 0.15) {
      updateGyro(gyro, dt);

      if (straightControlActive) {
        IMUcontroller(dt);
      }
    } else {
      setGyroGap(dt <= 0.0 ? "ZERO_DT" : "LARGE_DT");
    }
  }

  currentGyroZ = gyro;
  lastImuTime = now;
  imuValid = true;
}

void updateGyro(double gyro, double dt) {
  double previousRate = currentGyroZ - gyroBias;
  double newRate = gyro - gyroBias;

  gyroYaw += (previousRate + newRate) * 0.5 * dt;

  double alpha = dt / (gyroFilterTime + dt);
  gyroRate += alpha * (newRate - gyroRate);
}

void IMUcontroller(double dt) {
  double error = gyroYaw - targetYaw;

  double proportional = Kp_gyro * error;
  double derivative = Kd_gyro * gyroRate;
  double correction = proportional +
                      Ki_gyro * gyroIntegral +
                      derivative;

  // Integral anti-windup
  if (Ki_gyro > 0.0) {
    if ((correction < maxImuCor && error > 0.0) ||
        (correction > -maxImuCor && error < 0.0)) {
      gyroIntegral += error * dt;
    }

    gyroIntegral = constrain(gyroIntegral,
                            -maxIntegralCor / Ki_gyro,
                             maxIntegralCor / Ki_gyro);

    correction = proportional +
                 Ki_gyro * gyroIntegral +
                 derivative;
  }

  correction = constrain(correction,
                        -(double)maxImuCor,
                         (double)maxImuCor);

  PcontrolRight = (int)round(correction);
  PcontrolLeft = PcontrolRight;
}

void setGyroGap(const char* reason) {
  if (!gyroGap) gyroGapReason = reason;
  gyroGap = true;
}

bool imuFresh() {
  return imuValid && millis() - lastImuTime < IMU_TIMEOUT_MS;
}

bool gyroHealthy() {
  if (gyroGap) return false;

  if (!imuValid || millis() - lastImuTime >= GYRO_TIMEOUT_MS) {
    setGyroGap("TIMEOUT");
    return false;
  }
  return true;
}

bool calibrateGyroBias() {
  double sum = 0.0;
  int samples = 0;
  unsigned long startTime = millis();
  unsigned long previousSample = lastImuTime;

  while (samples < 20 && millis() - startTime < 2000) {
    readSerial();
    if (stopRequested) return false;

    if (imuFresh() && lastImuTime != previousSample) {
      previousSample = lastImuTime;

      if (fabs(currentGyroZ) > 5.0) {
        Serial.println("#ERROR,Calibration motion");
        return false;
      }

      sum += currentGyroZ;
      samples++;
    }
    delay(5);
  }

  if (samples < 20) return false;

  gyroBias = sum / samples;
  gyroRate = 0.0;
  return true;
}

void calculateThetaRight() {
  bool found = false;

  for (int i = 0; i < 8; i++) {
    highRight = pulseIn(pinFeedbackRight, HIGH, ENCODER_TIMEOUT_US);
    lowRight = pulseIn(pinFeedbackRight, LOW, ENCODER_TIMEOUT_US);
    cycleTimeRight = highRight + lowRight;

    if (highRight > 0 && lowRight > 0 &&
        cycleTimeRight >= 950 && cycleTimeRight <= 1200) {
      found = true;
      break;
    }
  }

  if (!found) {
    encoderValid = false;
    return;
  }

  dutyCycleRight = (float)(highRight * 100.0) / (float)cycleTimeRight;
  thetaRight = 359.0 - ((dutyCycleRight - 2.9) * 360.0) / (97.1 - 2.9 + 1);
}

void calculateThetaLeft() {
  bool found = false;

  for (int i = 0; i < 8; i++) {
    highLeft = pulseIn(pinFeedbackLeft, HIGH, ENCODER_TIMEOUT_US);
    lowLeft = pulseIn(pinFeedbackLeft, LOW, ENCODER_TIMEOUT_US);
    cycleTimeLeft = highLeft + lowLeft;

    if (highLeft > 0 && lowLeft > 0 &&
        cycleTimeLeft >= 950 && cycleTimeLeft <= 1200) {
      found = true;
      break;
    }
  }

  if (!found) {
    encoderValid = false;
    return;
  }

  dutyCycleLeft = (float)(highLeft * 100.0) / (float)cycleTimeLeft;
  thetaLeft = 359.0 - ((dutyCycleLeft - 2.9) * 360.0) / (97.1 - 2.9 + 1);
}

void updateOdometry() {
  deltaThetaRight = thetaRight - thetaRightP;
  deltaThetaLeft = thetaLeft - thetaLeftP;

  if (deltaThetaRight > 180.0) deltaThetaRight -= 360.0;
  if (deltaThetaRight < -180.0) deltaThetaRight += 360.0;
  if (deltaThetaLeft > 180.0) deltaThetaLeft -= 360.0;
  if (deltaThetaLeft < -180.0) deltaThetaLeft += 360.0;

  totalThetaRight += deltaThetaRight;
  totalThetaLeft += deltaThetaLeft;

  distanceRight = totalThetaRight * wheelPerimeter / 360.0;
  distanceLeft = totalThetaLeft * wheelPerimeter / 360.0;

  thetaRightP = thetaRight;
  thetaLeftP = thetaLeft;
}

void resetMovementTotals() {
  totalThetaRight = 0.0;
  totalThetaLeft = 0.0;
  deltaThetaRight = 0.0;
  deltaThetaLeft = 0.0;
  distanceRight = 0.0;
  distanceLeft = 0.0;
  PcontrolRight = 0;
  PcontrolLeft = 0;
  gyroYaw = 0.0;
  gyroRate = 0.0;
  gyroIntegral = 0.0;
  gyroGap = false;
  gyroTracking = false;
  straightControlActive = false;
  gyroGapReason = "NONE";
}

void motorsStop() {
  if (servoRight.attached()) {
    servoRight.writeMicroseconds(speedStop);
  }
  if (servoLeft.attached()) {
    servoLeft.writeMicroseconds(speedStop);
  }

  delay(120);
  servoRight.detach();
  servoLeft.detach();
}

void move(double distance, int speedR, int speedL, int dir, bool controller) {
  if (stopRequested) return;

  resetMovementTotals();
  readSerial();

  if (!imuFresh()) {
    Serial.println("#ERROR,IMU unavailable");
    stopRequested = true;
    return;
  }

  if (!calibrateGyroBias()) {
    Serial.println("#ERROR,Gyro calibration failed");
    stopRequested = true;
    return;
  }

  encoderValid = true;
  calculateThetaRight();
  calculateThetaLeft();

  if (!encoderValid) {
    Serial.println("#ERROR,Encoder unavailable");
    stopRequested = true;
    return;
  }

  thetaRightP = thetaRight;
  thetaLeftP = thetaLeft;

  readSerial();
  if (stopRequested) return;

  if (!imuFresh() || millis() - lastImuTime >= GYRO_TIMEOUT_MS) {
    Serial.println("#ERROR,IMU unavailable");
    stopRequested = true;
    return;
  }

  gyroTracking = true;
  straightControlActive = (abs(dir) == 1 && controller);

  double turnedAngle = 0.0;
  double requiredWheelAngle = distance * (wheelBase / wheelDiameter);
  unsigned long settledSince = 0;
  unsigned long lastTurnSample = lastImuTime;
  unsigned long movementStart = millis();
  unsigned long timeout = (abs(dir) == 1) ? MOVE_TIMEOUT_MS : TURN_TIMEOUT_MS;
  bool completed = false;

  servoRight.attach(pinControlRight);
  servoLeft.attach(pinControlLeft);
  servoRight.writeMicroseconds(speedR);
  servoLeft.writeMicroseconds(speedL);

  while (!stopRequested) {
    readSerial();
    if (stopRequested) break;

    if (!gyroHealthy()) {
      stopRequested = true;
      break;
    }

    if (millis() - movementStart >= timeout) {
      Serial.println("#ERROR,Movement timeout");
      stopRequested = true;
      break;
    }

    if (abs(dir) == 2 && lastImuTime == lastTurnSample) {
      delay(5);
      continue;
    }

    encoderValid = true;
    calculateThetaRight();
    calculateThetaLeft();

    if (!encoderValid) {
      Serial.println("#ERROR,Encoder unavailable");
      stopRequested = true;
      break;
    }

    updateOdometry();
    readSerial();

    if (stopRequested) break;

    if (!gyroHealthy()) {
      stopRequested = true;
      break;
    }

    // Straight movement
    if (abs(dir) == 1) {
      double travelledDistance =
          (fabs(distanceRight) + fabs(distanceLeft)) / 2.0;

      if (travelledDistance >= distance) {
        completed = true;
        break;
      }

      servoRight.writeMicroseconds(speedR + PcontrolRight);
      servoLeft.writeMicroseconds(speedL + PcontrolLeft);
    }

    // Turning
    else if (abs(dir) == 2) {
      lastTurnSample = lastImuTime;
      turnedAngle = (dir == 2) ? -gyroYaw : gyroYaw;

      double remainingAngle = distance - turnedAngle;
      double angularRate = (dir == 2) ?
                          -(currentGyroZ - gyroBias) :
                           (currentGyroZ - gyroBias);

      if (fabs(totalThetaRight) > requiredWheelAngle * 2.0 ||
          fabs(totalThetaLeft) > requiredWheelAngle * 2.0) {
        Serial.println("#ERROR,Turn encoder limit");
        stopRequested = true;
        break;
      }

      if (fabs(remainingAngle) <= turnTolerance || remainingAngle < 0.0) {
        servoRight.writeMicroseconds(speedStop);
        servoLeft.writeMicroseconds(speedStop);

        if (fabs(angularRate) <= turnRateTolerance) {
          if (settledSince == 0) settledSince = millis();

          if (millis() - settledSince >= turnSettlingTime) {
            if (fabs(remainingAngle) <= turnTolerance) {
              completed = true;
            } else {
              Serial.println("#ERROR,Turn overshoot");
              stopRequested = true;
            }
            break;
          }
        } else {
          settledSince = 0;
        }
      } else {
        settledSince = 0;

        double effort = Kp_turn * remainingAngle - Kd_turn * angularRate;
        effort = constrain(effort, -1.0, 1.0);

        if (effort < 0.02) {
          servoRight.writeMicroseconds(speedStop);
          servoLeft.writeMicroseconds(speedStop);
        } else {
          double scale = max(minTurnScale, effort);
          double wheelError = fabs(totalThetaRight) - fabs(totalThetaLeft);
          double balance = 0.0;

          if (controller && remainingAngle > 5.0) {
            balance = constrain(Kp_turnEncoder * wheelError,
                              -(double)maxTurnBalanceCor,
                               (double)maxTurnBalanceCor);
          }

          int directionSign = (speedR > speedStop) ? 1 : -1;

          int pwmR = (int)round(speedStop +
                     (speedR - speedStop) * scale -
                     directionSign * balance);

          int pwmL = (int)round(speedStop +
                     (speedL - speedStop) * scale +
                     directionSign * balance);

          servoRight.writeMicroseconds(pwmR);
          servoLeft.writeMicroseconds(pwmL);
        }
      }
    }
    delay(5);
  }

  servoRight.writeMicroseconds(speedStop);
  servoLeft.writeMicroseconds(speedStop);

  straightControlActive = false;
  unsigned long stopTime = millis();

  while (millis() - stopTime < 120) {
    readSerial();
    delay(5);
  }

  encoderValid = true;
  calculateThetaRight();
  calculateThetaLeft();

  if (encoderValid) {
    updateOdometry();
  } else {
    completed = false;
    stopRequested = true;
    Serial.println("#ERROR,Final encoder reading failed");
  }

  servoRight.detach();
  servoLeft.detach();
  readSerial();

  if (millis() - lastImuTime >= GYRO_TIMEOUT_MS) {
    setGyroGap("FINAL_TIMEOUT");
  }

  if (gyroGap) {
    completed = false;
    stopRequested = true;
    Serial.print("#ERROR,Gyro gap,");
    Serial.println(gyroGapReason);
  }

  if (abs(dir) == 2) {
    turnedAngle = (dir == 2) ? -gyroYaw : gyroYaw;
    double remainingAngle = distance - turnedAngle;

    if (completed && fabs(remainingAngle) > turnTolerance) {
      completed = false;
      stopRequested = true;
      Serial.println("#ERROR,Final turn outside tolerance");
    }
  }

  gyroTracking = false;

  if (completed && !stopRequested) {
    Serial.println("#COMPLETED");
  } else {
    Serial.println("#ABORTED");
  }

  printInfos();
}


void printInfos(){
  Serial.print(thetaRight);
  Serial.print(",");
  Serial.print(thetaLeft);
  Serial.print(",");
  Serial.print(deltaThetaRight);
  Serial.print(",");
  Serial.print(deltaThetaLeft);
  Serial.print(",");
  Serial.print(totalThetaRight);
  Serial.print(",");
  Serial.print(totalThetaLeft);
  Serial.print(",");
  Serial.print(distanceRight);
  Serial.print(",");
  Serial.println(distanceLeft);
}
