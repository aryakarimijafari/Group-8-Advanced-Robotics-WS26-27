#include <Servo.h>

Servo servoRight;
Servo servoLeft;

//Motorconnections
constexpr int pinFeedbackLeft = 2;
constexpr int pinFeedbackRight = 4;
constexpr int pinControlLeft = 3;
constexpr int pinControlRight = 5;

int turnRightServoR = 1550, turnRightServoL = 1546;  // nT
int turnLeftServoR = 1455, turnLeftServoL = 1459;// nT
int speedStop = 1513;
int speedForwardRight = 1445, speedForwardLeft = 1545;
int speedBackwardRight = 1551, speedBackwardLeft = 1445;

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
double totalThetaRight = 0.0, totalThetaLeft = 0.0;

double wheelDiameter = 6.6, wheelBase = 10.25; // cm
double wheelPerimeter = 3.14159 * wheelDiameter;
double distanceRight = 0.0, distanceLeft = 0.0;

//controller parameters
const int cor = 7;  // forward/backward correction
const int Acor = 6;  // angular correction
int PcontrolRight = 0, PcontrolLeft = 0;
const double distanceThreshold = 0.15; // cm/degree
const double angularThreshold = 0.1;
//const double rightTurnFactor =1, leftTurnFactor = 1; //0.984,0.989 //0.984,0.983

void calculateThetaRight();
void calculateThetaLeft();
void updateOdometry();
void Pcontroller(int dir);
void resetMovementTotals();
void move(double distance, int speedR, int speedL, int dir, bool controller);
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
      case 'f':      //forward 40cm without controller
        move(40.0, speedForwardRight, speedForwardLeft, 1, false);
        break;
      case 'b': //backward 40cm without controller
        move(40.0, speedBackwardRight, speedBackwardLeft, -1, false);
        break;
      case 'q': // 200f 200b
        move(200.0, speedForwardRight, speedForwardLeft, 1, true);
        delay(1000);
        move(200.0, speedBackwardRight, speedBackwardLeft, -1, true);
        break;
      case 'r':  //turn right 90 degrees without controller
        move(90.0, turnRightServoR, turnRightServoL, 2, false);
        break;  
      case 'l':   //turn left 90 degrees without controller
        move(90.0, turnLeftServoR, turnLeftServoL, -2, false);
        break;
      case 't':  //move in a square
          for (int i = 0; i < 4; i++) {
          move(40.0, speedForwardRight, speedForwardLeft, 1, true);
          move(90.0, turnLeftServoR, turnLeftServoL,  -2, true);
        }
        break;
      // case 'p':  //move diagonally in a square
      //     move(40.0, speedForwardRight, speedForwardLeft, 1, true);
      //     move(135.0, turnRightServoR, turnRightServoL, 2, true);
      //     move(57.5, speedForwardRight, speedForwardLeft, 1, true);
      //     move(135.0, turnLeftServoR, turnLeftServoL, -2, true);
      //     move(40.0, speedForwardRight, speedForwardLeft, 1, true);
      //     move(135.0, turnLeftServoR, turnLeftServoL, -2, true);
      //     move(57.5, speedForwardRight, speedForwardLeft, 1, true);
      //     move(135.0, turnRightServoR, turnRightServoL, 2, true);
      //   break;
      case 'e': // diagonally but another position
          move(40.0, speedForwardRight, speedForwardLeft, 1, true);
          move(135.0, turnLeftServoR, turnLeftServoL, -2, true);
          move(56.5, speedForwardRight, speedForwardLeft, 1, true);
          move(135.0, turnRightServoR, turnRightServoL, 2, true);
          move(40.0, speedForwardRight, speedForwardLeft, 1, true);
          move(135.0, turnRightServoR, turnRightServoL, 2, true);
          move(56.5, speedForwardRight, speedForwardLeft, 1, true);
          move(135.0, turnLeftServoR, turnLeftServoL, -2, true);
          delay(1000);
          for (int i = 0; i < 4; i++) {
          move(40.0, speedForwardRight, speedForwardLeft, 1, true);
          move(90.0, turnLeftServoR, turnLeftServoL,  -2, true);
        }
        break;
      case 's': //stop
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
  
  double error = (abs(dir)==1) ? fabs(distanceRight) - fabs(distanceLeft) : fabs(totalThetaRight) - fabs(totalThetaLeft);
  double Threshold = (abs(dir)==1) ? distanceThreshold : angularThreshold;
  if (error > Threshold) {   // Right wheel is ahead of left wheel
        switch (dir) {
            case 1:     
                PcontrolRight = cor, PcontrolLeft = cor;
                break;
            case -1:    
                PcontrolRight = -cor, PcontrolLeft = -cor;
                break;
            case 2:     
                PcontrolRight = -Acor, PcontrolLeft = Acor;
                break;
            case -2:    
                PcontrolRight = Acor, PcontrolLeft = -Acor;
                break;
        }
    }
  else if (error < -Threshold) { // Left wheel is ahead of right wheel
        switch (dir) {
            case 1:     
                PcontrolRight = -cor, PcontrolLeft = -cor;
                break;
            case -1:    
                PcontrolRight = cor, PcontrolLeft = cor;
                break;
            case 2:     
                PcontrolRight = Acor, PcontrolLeft = -Acor;
                break;
            case -2:    
                PcontrolRight = -Acor, PcontrolLeft = Acor;
                break;
        }
    }

  else {
    PcontrolRight = 0, PcontrolLeft = 0;
  }
}
void resetMovementTotals() {
  totalThetaRight = 0.0;
  totalThetaLeft = 0.0;
  distanceRight = 0.0;
  distanceLeft = 0.0;
  PcontrolRight = 0;
  PcontrolLeft = 0;
}

void move(double distance, int speedR, int speedL, int dir, bool controller) {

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
        if (controller){
          Pcontroller(dir);
        } else {
          PcontrolRight=0;
          PcontrolLeft=0;
        }
        servoRight.writeMicroseconds(speedR + PcontrolRight);
        servoLeft.writeMicroseconds(speedL + PcontrolLeft);
      } break;
    case 2:  {
      double requiredWheelAngle = distance * (wheelBase / wheelDiameter);
    //  requiredWheelAngle *= (dir == 2) ? rightTurnFactor : leftTurnFactor;

      while ((fabs(totalThetaRight) < requiredWheelAngle) || (fabs(totalThetaLeft) < requiredWheelAngle)) {
        delay(50);
        calculateThetaRight();
        calculateThetaLeft();
        updateOdometry();
        if (controller){
          Pcontroller(dir);
        } else {
          PcontrolRight=0;
          PcontrolLeft=0;
        }
        servoRight.writeMicroseconds(speedR + PcontrolRight);
        servoLeft.writeMicroseconds(speedL + PcontrolLeft);
      } break;
    }
    default:
      break;
  }
  
  servoRight.writeMicroseconds(speedStop);
  servoLeft.writeMicroseconds(speedStop);
  delay(300);
  calculateThetaRight();
  calculateThetaLeft();
  updateOdometry();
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
  // Serial.print(",");
  // Serial.print(PcontrolRight);
  // Serial.print(",");
  // Serial.println(PcontrolLeft);
}