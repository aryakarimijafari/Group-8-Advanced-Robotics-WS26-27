#include <Servo.h>

Servo servoRight;
Servo servoLeft;

//Motorconnections
constexpr int pinFeedbackLeft = 2;
constexpr int pinFeedbackRight = 4;
constexpr int pinControlLeft = 3;
constexpr int pinControlRight = 5;

int speedTurnRight = 88;
int speedTurnLeft = 96;
int speedStop = 94;
int pos = 0;
int speedForwardRight = 89;  //forward calibration
int speedForwardLeft = 96;
int speedBackwardRight = 98;  // Backward motor calibration
int speedBackwardLeft = 88;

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

double wheelDiameter = 3.0;
double wheelPerimeter = 3.14159 * wheelDiameter;

double distanceRight = 0.0, distanceLeft = 0.0;

void calculateThetaRight();
void calculateThetaLeft();
void updateOdometry();
void printInfos();

void setup(){
  Serial.begin(9600);
  pinMode(pinFeedbackRight, INPUT);
  pinMode(pinFeedbackLeft, INPUT);
  calculateThetaRight();
  calculateThetaLeft();

  thetaRightP = thetaRight;
  thetaLeftP = thetaLeft;

  turnsRight = 0;
  turnsLeft = 0;
  } 

void loop(){
  if (Serial.available() > 0){
    keyCommand = Serial.read();
    
    switch(keyCommand){
      case 'f': 
        servoRight.attach(pinControlRight);
        servoLeft.attach(pinControlLeft);
          servoRight.write(speedForwardRight);
          servoLeft.write(speedForwardLeft);
          delay(500);
          servoRight.detach();
          servoLeft.detach();
          calculateThetaRight();
          calculateThetaLeft();
          updateOdometry();
          printInfos();
        break;
      case 'b': 
        servoRight.attach(pinControlRight);
        servoLeft.attach(pinControlLeft);
          servoRight.write(speedBackwardRight);
          servoLeft.write(speedBackwardLeft);
          delay(500);
          servoRight.detach();
          servoLeft.detach();
          calculateThetaRight();
          calculateThetaLeft();
          updateOdometry();
          printInfos();
        break;
      case 'r':
        servoRight.attach(pinControlRight);
        servoLeft.attach(pinControlLeft);
        servoRight.write(speedTurnRight);
        servoLeft.write(speedTurnRight);
        delay(300);
        servoRight.detach();
        servoLeft.detach();
        break;
      case 'l':
        servoRight.attach(pinControlRight);
        servoLeft.attach(pinControlLeft);
        servoRight.write(speedTurnLeft);
        servoLeft.write(speedTurnLeft);
        delay(300);
        servoRight.detach();
        servoLeft.detach();
        break;
      case 's': 
        servoRight.attach(pinControlRight);
        servoLeft.attach(pinControlLeft);
        servoRight.write(speedStop);
        servoLeft.write(speedStop);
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

  // Calculate right wheel angular displacement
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

  // Save current angles for the next measurement
  thetaRightP = thetaRight;
  thetaLeftP = thetaLeft;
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
}