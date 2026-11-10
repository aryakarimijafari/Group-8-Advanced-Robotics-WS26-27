#include <Servo.h>

Servo servoRight;
Servo servoLeft;

//Motorconnections
constexpr int pinFeedbackLeft = 2;
constexpr int pinFeedbackRight = 4;
constexpr int pinControlLeft = 3;
constexpr int pinControlRight = 5;

int turnRightServoR    = 1546;  //  not tuned
int turnRightServoL    = 1550;  // nT
int turnLeftServoR     = 1455;  // nT
int turnLeftServoL     = 1458;// nT
int speedStop = 1513;
int speedForwardRight = 1455;  //forward
int speedForwardLeft = 1533;
int speedBackwardRight = 1555;  // Backward 
int speedBackwardLeft = 1460;

unsigned long highRight = 0, highLeft = 0;
unsigned long lowRight = 0, lowLeft = 0;
char keyCommand;
double dutyCycleRight = 0.0, dutyCycleLeft = 0.0;
unsigned long cycleTimeRight, cycleTimeLeft;
double totalCycle = 1098.901;
double thetaRight = 0.0, thetaLeft = 0.0;
double thetaRightP = 0.0, thetaLeftP = 0.0;
int turnsRight = 0, turnsLeft = 0;
double deltaThetaRight = 0.0, deltaThetaLeft = 0.0;
double totalThetaRight = 0.0,totalThetaLeft = 0.0;

double wheelDiameter = 6.0;
double wheelPerimeter = 3.14159 * wheelDiameter;
double distanceRight = 0.0, distanceLeft = 0.0;

//controller parameters
const int cor = 7;
const int Acor = 7;
int PcontrolRight = 0;
int PcontrolLeft = 0;
const double distanceThreshold = 0.1; // cm

void calculateThetaRight();
void calculateThetaLeft();
void updateOdometry();
void Pcontroller(int dir);
void resetMovementTotals();
void move(double distance, int speedR, int speedL, int dir);
void printInfos();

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
  if (Serial.available() > 0){
    keyCommand = Serial.read();
    
    switch(keyCommand){
      case 'f':
        move(40.0, speedForwardRight, speedForwardLeft, 1);
        break;
      case 'b':
        move(40.0, speedBackwardRight, speedBackwardLeft, -1);
        break;
      case 'q': // 200f 200b
        move(200.0, speedForwardRight, speedForwardLeft, 1);
        delay(1000);
        move(200.0, speedBackwardRight, speedBackwardLeft, -1);
        break;
      case 'r':
        move(90.0, turnRightServoR, turnRightServoL, 2);
        break;  
      case 'l':
        move(90.0, turnLeftServoR, turnLeftServoL, -2);
        break;
      case 't':
        for (int i = 0; i < 2; i++) {
          move(40.0, speedForwardRight, speedForwardLeft, 1);
          move(90.0, turnLeftServoR, turnLeftServoL, -2);
          move(40.0, speedForwardRight, speedForwardLeft, 1);
          move(90.0, turnLeftServoR, turnLeftServoL, -2);
          move(40.0, speedForwardRight, speedForwardLeft, 1);
          move(90.0, turnLeftServoR, turnLeftServoL, -2);
          move(40.0, speedForwardRight, speedForwardLeft, 1);
          move(90.0, turnLeftServoR, turnLeftServoL, -2);
        } 
        break;
      case 'p':
        for (int i = 0; i < 2; i++) {
          move(40.0, speedForwardRight, speedForwardLeft, 1);
          move(135.0, turnLeftServoR, turnLeftServoL, -2);
          move(57.0, speedForwardRight, speedForwardLeft, 1);
          move(135.0, turnLeftServoR, turnLeftServoL, -2);
          move(40.0, speedForwardRight, speedForwardLeft, 1);
          move(135.0, turnLeftServoR, turnLeftServoL, -2);
          move(57.0, speedForwardRight, speedForwardLeft, 1);
          move(135.0, turnLeftServoR, turnLeftServoL, -2);
        }
        break;
      case 's': 
        servoRight.attach(pinControlRight);
        servoLeft.attach(pinControlLeft);
        servoRight.writeMicroseconds(speedStop);
        servoLeft.writeMicroseconds(speedStop);
        delay(500);
        servoRight.detach();
        servoLeft.detach();
        break;
      default: break;
    }   
  }
}

void calculateThetaRight(){
  while(1){
            highRight = pulseIn(pinFeedbackRight, HIGH);
            lowRight = pulseIn(pinFeedbackRight, LOW);
            cycleTimeRight = highRight + lowRight;
            if (cycleTimeRight > 950 && cycleTimeRight < 1200) break;
  }
  dutyCycleRight = (float)(highRight * 100.0) / (float)cycleTimeRight;
  thetaRight = (360.0 - 1.0) - ((dutyCycleRight - 2.9) * 360.0) / ( 97.1 - 2.9 + 1);
}

void calculateThetaLeft(){
  while(1){
            highLeft = pulseIn(pinFeedbackLeft, HIGH);
            lowLeft = pulseIn(pinFeedbackLeft, LOW);
            cycleTimeLeft = highLeft + lowLeft;  
            if (cycleTimeLeft > 950 && cycleTimeLeft < 1200) break;
            }
  dutyCycleLeft = (float)(highLeft * 100.0) / (float)cycleTimeLeft;
  thetaLeft = (360.0 - 1.0) - ((dutyCycleLeft - 2.9) * 360.0) / ( 97.1 - 2.9 + 1);
}

void updateOdometry() {

  //  right wheel angular displacement
  deltaThetaRight = thetaRight - thetaRightP;
  if (deltaThetaRight > 180) deltaThetaRight -= 360;
  else if (deltaThetaRight < -180) deltaThetaRight += 360;

  // Calculate left wheel angular displacement
  deltaThetaLeft = thetaLeft - thetaLeftP;
  if (deltaThetaLeft > 180)  deltaThetaLeft -= 360;
  else if (deltaThetaLeft < -180)  deltaThetaLeft += 360;

  // Accumulate angular displacement
  totalThetaRight += deltaThetaRight;
  totalThetaLeft += deltaThetaLeft;
  distanceRight = totalThetaRight * wheelPerimeter / 360.0;
  distanceLeft = totalThetaLeft * wheelPerimeter / 360.0;

  thetaRightP = thetaRight;
  thetaLeftP = thetaLeft;
}
void Pcontroller(int dir) {

  double rightDistance = fabs(distanceRight);
  double leftDistance = fabs(distanceLeft);
  double error = rightDistance - leftDistance;

  if (error > distanceThreshold) {
        switch (dir) {
            case 1:     // Forward
                PcontrolRight = Acor;
                PcontrolLeft = cor;
                break;
            case -1:    // Backward
                PcontrolRight = -Acor;
                PcontrolLeft = -cor;
                break;
            case 2:     // Turn right
                PcontrolRight = 0;
                PcontrolLeft = -cor;
                break;
            case -2:    // Turn left
                PcontrolRight = 0;
                PcontrolLeft = cor;
                break;
        }
    }
  else if (error < -distanceThreshold) {
        switch (dir) {
            case 1:     // Forward
                PcontrolRight = -cor;
                PcontrolLeft = -Acor;
                break;
            case -1:    // Backward
                PcontrolRight = cor;
                PcontrolLeft = Acor;
                break;
            case 2:     // Turn right
                PcontrolRight = -cor;
                PcontrolLeft = 0;
                break;
            case -2:    // Turn left
                PcontrolRight = cor;
                PcontrolLeft = 0;
                break;
        }
    }

  else {
    PcontrolRight = 0;
    PcontrolLeft = 0;
  }
}
void resetMovementTotals() {
  totalThetaRight = 0.0;
  totalThetaLeft = 0.0;
  distanceRight = 0.0;
  distanceLeft = 0.0;
  PcontrolRight = 0;
  PcontrolLeft = 0;
  error = 0.0;
}

void move(double distance, int speedR, int speedL, int dir) {

  int absdir = abs(dir);
  resetMovementTotals();
  servoRight.attach(pinControlRight);
  servoLeft.attach(pinControlLeft);
  servoRight.writeMicroseconds(speedR);
  servoLeft.writeMicroseconds(speedL);
  switch (absdir) {
    case 1:  // Forward or backward
      while ((fabs(distanceRight) < distance) || (fabs(distanceLeft) < distance)) {
        delay(100);
        calculateThetaRight();
        calculateThetaLeft();
        updateOdometry();
        Pcontroller(dir);
        servoRight.writeMicroseconds(speedR + PcontrolRight);
        servoLeft.writeMicroseconds(speedL + PcontrolLeft);
      } break;
    case 2:  
     while ((fabs(totalThetaRight) < distance) || (fabs(totalThetaLeft) < distance)) {
        delay(50);
        calculateThetaRight();
        calculateThetaLeft();
        updateOdometry();
        Pcontroller(dir);
        servoRight.writeMicroseconds(speedR + PcontrolRight);
        servoLeft.writeMicroseconds(speedL + PcontrolLeft);
      } break;

    default:
      break;
  }

  servoRight.writeMicroseconds(speedStop);
  servoLeft.writeMicroseconds(speedStop);
  delay(300);
  servoRight.detach();
  servoLeft.detach();
  printInfos();
}

void printInfos() {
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
  Serial.print(",");
  Serial.print(PcontrolRight);
  Serial.print(",");
  Serial.println(PcontrolLeft);
}