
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

unsigned long highRight = 0, highLeft = 0;
unsigned long lowRight = 0, lowLeft = 0;
char keyCommand = 0;
double dutyCycleRight = 0.0, dutyCycleLeft = 0.0;
unsigned long cycleTimeRight, cycleTimeLeft;
double totalCycle = 1098.901;
double thetaRight = 0.0, thetaLeft = 0.0;
double thetaRightP = 0.0, thetaLeftP = 0.0;
double deltaThetaRight = 0.0, deltaThetaLeft = 0.0;
double totalThetaRight = 0.0, totalThetaLeft = 0.0;

double wheelDiameter = 6.6, wheelBase = 10.25;
double wheelPerimeter = 3.14159 * wheelDiameter;
double distanceRight = 0.0, distanceLeft = 0.0;

//Controller parameters
int PcontrolRight = 0, PcontrolLeft = 0;
const double Kp_imu = 0.8;
const double Kp_encoder = 2.6;
const int maxImuCor = 12;

//Turning PD controller
const double Kp_turn = 0.035;
const double Kd_turn = 0.014;
const double Kp_turnEncoder = 0.15;
const double turnTolerance = 0.8;
const double turnRateTolerance = 3.0;
const double minTurnScale = 0.8;
const int maxTurnBalanceCor = 8;
const unsigned long turnSettlingTime = 250;

//IMU parameters
double currentYaw = 0.0;
double currentGyroZ = 0.0;
double targetYaw = 0.0;
unsigned long lastImuTime = 0;
bool imuValid = false;
const unsigned long IMU_TIMEOUT_MS = 500;

const unsigned long ENCODER_TIMEOUT_US = 3000;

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
void readSerial();
void processImuPacket();
void IMUcontroller(int dir);
double wrap180(double angle);
bool imuFresh();
void motorsStop();

void setup(){
  Serial.begin(9600);
  pinMode(pinFeedbackRight, INPUT);
  pinMode(pinFeedbackLeft, INPUT);
  calculateThetaRight();
  calculateThetaLeft();
  thetaRightP = thetaRight;
  thetaLeftP = thetaLeft;
}

void loop(){
  readSerial();

  if(stopRequested){
    motorsStop();
    commandCount = 0;
    stopRequested = false;
    return;
  }

  if(commandCount > 0){
    keyCommand = commandBuffer[0];
    commandCount--;
    memmove(commandBuffer, commandBuffer + 1, commandCount);

    switch(keyCommand){
      case 'f':
        move(200.0, speedForwardRight, speedForwardLeft, 1, true);
        break;
      case 'b':
        move(40.0, speedBackwardRight, speedBackwardLeft, -1, true);
        break;
      case 'q':
        move(200.0, speedForwardRight, speedForwardLeft, 1, true);
        if(!stopRequested){
          delay(1000);
          move(200.0, speedBackwardRight, speedBackwardLeft, -1, true);
        }
        break;
      case 'r':
        move(90.0, turnRightServoR, turnRightServoL, 2, true);
        break;
      case 'l':
        move(90.0, turnLeftServoR, turnLeftServoL, -2, true);
        break;
      case 'e':
        move(40.0, speedForwardRight, speedForwardLeft, 1, true);
        move(135.0, turnLeftServoR, turnLeftServoL, -2, true);
        move(56.5, speedForwardRight, speedForwardLeft, 1, true);
        move(135.0, turnRightServoR, turnRightServoL, 2, true);
        move(40.0, speedForwardRight, speedForwardLeft, 1, true);
        move(135.0, turnRightServoR, turnRightServoL, 2, true);
        move(56.5, speedForwardRight, speedForwardLeft, 1, true);
        move(135.0, turnLeftServoR, turnLeftServoL, -2, true);
        delay(1000);
        for(int i = 0; i < 4 && !stopRequested; i++){
          move(40.0, speedForwardRight, speedForwardLeft, 1, true);
          move(90.0, turnLeftServoR, turnLeftServoL, -2, true);
        }
        break;
      case 'h':
        for(int i = 0; i < 6 && !stopRequested; i++){
          move(50.0, speedForwardRight, speedForwardLeft, 1, true);
          move(60.0, turnLeftServoR, turnLeftServoL, -2, true);
        }
        break;
      case 's':
        motorsStop();
        break;
      default:
        break;
    }

    if(stopRequested){
      motorsStop();
      commandCount = 0;
      stopRequested = false;
    }
  }
}

void readSerial(){
  while(Serial.available() > 0){
    char c = Serial.read();

    if(imuReceiving){
      if(imuIndex == 0 && c == ',') continue;

      if(c == '\n' || c == '\r'){
        if(!imuOverflow){
          imuBuffer[imuIndex] = '\0';
          processImuPacket();
        }
        imuIndex = 0;
        imuReceiving = false;
        imuOverflow = false;
      } else if(!imuOverflow){
        if(imuIndex < sizeof(imuBuffer) - 1){
          imuBuffer[imuIndex++] = c;
        } else {
          imuOverflow = true;
        }
      }
      continue;
    }

    if(c == 'I'){
      imuReceiving = true;
      imuOverflow = false;
      imuIndex = 0;
    } else if(c == 's'){
      stopRequested = true;
      commandCount = 0;
      servoRight.writeMicroseconds(speedStop);
      servoLeft.writeMicroseconds(speedStop);
    } else if(c == 'f' || c == 'b' || c == 'q' ||
              c == 'r' || c == 'l' || c == 't' ||
              c == 'e' || c == 'h'){
      if(!stopRequested && commandCount < sizeof(commandBuffer)){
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

  double yaw = strtod(imuBuffer, &endYaw);
  double gyro = strtod(comma + 1, &endGyro);

  if(endYaw == imuBuffer || *endYaw != '\0') return;
  if(endGyro == comma + 1 || *endGyro != '\0') return;
  if(!isfinite(yaw) || !isfinite(gyro)) return;
  if(yaw < -180.0 || yaw > 180.0) return;
  if(fabs(gyro) > 2000.0) return;

  if(imuFresh() && fabs(wrap180(yaw - currentYaw)) > 25.0) return;

  currentYaw = yaw;
  currentGyroZ = gyro;
  lastImuTime = millis();
  imuValid = true;
}

bool imuFresh(){
  return imuValid && millis() - lastImuTime < IMU_TIMEOUT_MS;
}

double wrap180(double angle){
  while(angle > 180.0) angle -= 360.0;
  while(angle < -180.0) angle += 360.0;
  return angle;
}

void IMUcontroller(int dir){
  double yawError = wrap180(targetYaw - currentYaw);
  double encoderError = fabs(distanceRight) - fabs(distanceLeft);

  double correction = -Kp_imu * yawError + Kp_encoder * dir * encoderError;

  correction = constrain(correction, -maxImuCor, maxImuCor);
  PcontrolRight = (int)round(correction);
  PcontrolLeft = (int)round(correction);
}

void calculateThetaRight(){
  bool found = false;

  for(int attempt = 0; attempt < 8; attempt++){
    highRight = pulseIn(pinFeedbackRight, HIGH, ENCODER_TIMEOUT_US);
    lowRight = pulseIn(pinFeedbackRight, LOW, ENCODER_TIMEOUT_US);
    cycleTimeRight = highRight + lowRight;

    if(highRight > 0 && lowRight > 0 &&
       cycleTimeRight > 950 && cycleTimeRight < 1200){
      found = true;
      break;
    }
  }

  if(!found){
    encoderValid = false;
    return;
  }

  dutyCycleRight = (float)(highRight * 100.0) / (float)cycleTimeRight;
  thetaRight = 359.0 - ((dutyCycleRight - 2.9) * 360.0) / (97.1 - 2.9 + 1);
}

void calculateThetaLeft(){
  bool found = false;

  for(int attempt = 0; attempt < 8; attempt++){
    highLeft = pulseIn(pinFeedbackLeft, HIGH, ENCODER_TIMEOUT_US);
    lowLeft = pulseIn(pinFeedbackLeft, LOW, ENCODER_TIMEOUT_US);
    cycleTimeLeft = highLeft + lowLeft;

    if(highLeft > 0 && lowLeft > 0 &&
       cycleTimeLeft > 950 && cycleTimeLeft < 1200){
      found = true;
      break;
    }
  }

  if(!found){
    encoderValid = false;
    return;
  }

  dutyCycleLeft = (float)(highLeft * 100.0) / (float)cycleTimeLeft;
  thetaLeft = 359.0 - ((dutyCycleLeft - 2.9) * 360.0) / (97.1 - 2.9 + 1);
}

void updateOdometry(){
  deltaThetaRight = thetaRight - thetaRightP;
  if(deltaThetaRight > 180) deltaThetaRight -= 360;
  else if(deltaThetaRight < -180) deltaThetaRight += 360;

  deltaThetaLeft = thetaLeft - thetaLeftP;
  if(deltaThetaLeft > 180) deltaThetaLeft -= 360;
  else if(deltaThetaLeft < -180) deltaThetaLeft += 360;

  totalThetaRight += deltaThetaRight;
  totalThetaLeft += deltaThetaLeft;

  distanceRight = totalThetaRight * wheelPerimeter / 360.0;
  distanceLeft = totalThetaLeft * wheelPerimeter / 360.0;

  thetaRightP = thetaRight;
  thetaLeftP = thetaLeft;
}

void resetMovementTotals(){
  totalThetaRight = 0.0;
  totalThetaLeft = 0.0;
  distanceRight = 0.0;
  distanceLeft = 0.0;
  PcontrolRight = 0;
  PcontrolLeft = 0;
}

void motorsStop(){
  if(!servoRight.attached()) servoRight.attach(pinControlRight);
  if(!servoLeft.attached()) servoLeft.attach(pinControlLeft);

  servoRight.writeMicroseconds(speedStop);
  servoLeft.writeMicroseconds(speedStop);

  delay(120);
  servoRight.detach();
  servoLeft.detach();
}


void move(double distance,int speedR,int speedL,int dir,bool controller){
  if(stopRequested) return;
  resetMovementTotals();
  readSerial();
  if(stopRequested || !imuFresh()) return;

  encoderValid=true;
  calculateThetaRight();
  if(encoderValid) calculateThetaLeft();
  if(!encoderValid) return;

  thetaRightP = thetaRight;
  thetaLeftP = thetaLeft;
  targetYaw = currentYaw;

  double turnedAngle = 0.0;
  double previousYaw = currentYaw;
  double requiredWheelAngle = distance * (wheelBase/wheelDiameter);
  unsigned long settledSince= 0;
  unsigned long lastTurnSample = lastImuTime;

  servoRight.attach(pinControlRight);
  servoLeft.attach(pinControlLeft);
  servoRight.writeMicroseconds(speedR);
  servoLeft.writeMicroseconds(speedL);

  while(!stopRequested){
    readSerial();
    if(stopRequested) break;

    if(!imuFresh()){
      stopRequested=true;
      break;
    }

    if(abs(dir)==2 && lastImuTime==lastTurnSample){
      delay(5);
      continue;
    }

    encoderValid=true;
    calculateThetaRight();
    if(encoderValid) calculateThetaLeft();
    if(!encoderValid){
      stopRequested=true;
      break;
    }
    updateOdometry();

    if(abs(dir)==1){
      if(fabs(distanceRight)>=distance && fabs(distanceLeft)>=distance) break;

      if(controller) IMUcontroller(dir);
      else PcontrolRight=PcontrolLeft=0;

      int pwmR=fabs(distanceRight)>=distance?speedStop:speedR+PcontrolRight;
      int pwmL=fabs(distanceLeft)>=distance?speedStop:speedL+PcontrolLeft;

      servoRight.writeMicroseconds(pwmR);
      servoLeft.writeMicroseconds(pwmL);
    }
    else if(abs(dir)==2){
      lastTurnSample=lastImuTime;

      double yawStep=wrap180(currentYaw-previousYaw);
      previousYaw=currentYaw;
      turnedAngle+=(dir==2)?-yawStep:yawStep;

      double remainingAngle=distance-turnedAngle;
      double angularRate=(dir==2)?-currentGyroZ:currentGyroZ;

      if(fabs(remainingAngle)<=turnTolerance || remainingAngle<0){
        servoRight.writeMicroseconds(speedStop);
        servoLeft.writeMicroseconds(speedStop);

        if(fabs(angularRate)<=turnRateTolerance){
          if(settledSince==0) settledSince=millis();
          if(millis()-settledSince>=turnSettlingTime) break;
        }else settledSince=0;
      }
      else{
        settledSince=0;

        if(fabs(totalThetaRight)>requiredWheelAngle*2.0 ||
           fabs(totalThetaLeft)>requiredWheelAngle*2.0){
          stopRequested=true;
          break;
        }

        double effort=constrain(
          Kp_turn*remainingAngle-Kd_turn*angularRate,-1.0,1.0
        );

        if(effort<0.02){
          servoRight.writeMicroseconds(speedStop);
          servoLeft.writeMicroseconds(speedStop);
        }else{
          double scale=max(minTurnScale,effort);
          double wheelError=fabs(totalThetaRight)-fabs(totalThetaLeft);
          double balance=(controller && remainingAngle>5.0)?
            constrain(Kp_turnEncoder*wheelError,-maxTurnBalanceCor,maxTurnBalanceCor):0.0;
          double directionSign=speedR>speedStop?1.0:-1.0;

          int pwmR=(int)round(speedStop+(speedR-speedStop)*scale-directionSign*balance);
          int pwmL=(int)round(speedStop+(speedL-speedStop)*scale+directionSign*balance);

          servoRight.writeMicroseconds(pwmR);
          servoLeft.writeMicroseconds(pwmL);
        }
      }
    }
    else break;

    delay(abs(dir)==1?30:5);
  }

  servoRight.writeMicroseconds(speedStop);
  servoLeft.writeMicroseconds(speedStop);
  delay(120);

  readSerial();
  encoderValid=true;
  calculateThetaRight();
  if(encoderValid) calculateThetaLeft();
  if(encoderValid) updateOdometry();

  servoRight.detach();
  servoLeft.detach();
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
