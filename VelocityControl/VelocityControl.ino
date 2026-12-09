#include <Servo.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "wheel_velocity.h"

Servo servoRight;
Servo servoLeft;

constexpr int pinFeedbackLeft = 2;
constexpr int pinFeedbackRight = 4;
constexpr int pinControlLeft = 3;
constexpr int pinControlRight = 5;

int speedStop = 1505;

unsigned long highRight = 0, highLeft = 0;
unsigned long lowRight = 0, lowLeft = 0;
unsigned long cycleTimeRight = 0, cycleTimeLeft = 0;
double thetaRight = 0.0, thetaLeft = 0.0;
double thetaRightP = 0.0, thetaLeftP = 0.0;
double deltaThetaRight = 0.0, deltaThetaLeft = 0.0;
double odomThetaRight = 0.0, odomThetaLeft = 0.0;
// Geometry supplied by robot.yaml in each direct motion packet
double wheelDiameter = 0.0;
double wheelBase = 0.0;
int encoderSignLeft = 0, encoderSignRight = 0;
double linearVelocity = 0.0, angularVelocity = 0.0;

// Wheel velocity calibration
const wheel_velocity::Profile profileL = {{.000237,.054088,.118105,.190434,.264464},120.0,3.0,1.5};
const wheel_velocity::Profile profileR = {{.051652,.066522,.161720,.233164,.305338},120.0,3.0,1.5};
const bool profileHardwareVerified = true;

wheel_velocity::PI_C velocityPIL,velocityPIR;

double velocityL = 0.0,velocityR = 0.0;
double targetL = 0.0,targetR = 0.0;
unsigned long stallL = 0,stallR = 0;
unsigned long reverseL = 0,reverseR = 0;

int pwmR = 1505,pwmL = 1505;



bool encoderValid = false;
bool encoderReady = false;
bool visionValid = false;
bool running = false;

int visionMode = 0;

// Lane recovery
unsigned long recoveryStart = 0;
const unsigned long recoveryTimeout = 11000;
const double recoveryDistanceCm = 25.0;
double recoveryRight = 0.0,recoveryLeft = 0.0;

// Timing
unsigned long lastVisionTime = 0;
unsigned long lastEncoderTime = 0;
unsigned long lastMotionTime = 0;
unsigned long sampleT = 0;
unsigned long printT = 0;
unsigned long odomPrintT = 0;

double lastMotionThetaR = 0.0, lastMotionThetaL = 0.0;

// Timeout settings
const unsigned long ENCODER_TIMEOUT_US = 3000;
const unsigned long encoderTimeout = 100;
const unsigned long visionHoldTimeout = 500;
const unsigned long visionStopTimeout = 1200;

// Serial communication
char packetBuffer[112];
byte packetIndex = 0;
bool packetOverflow = false;

// Ultrasound
bool obstacleBlocked = true;
bool obstacleAwaitingVision = true;
unsigned long lastObstacleTime = 0;
const unsigned long obstacleTimeout = 500;

double wrap180(double angle){
  while(angle>180.0) angle-=360.0;
  while(angle<-180.0) angle+=360.0;
  return angle;
}

bool geometryReady(){
  return wheelDiameter>0.0 && wheelBase>0.0 &&
         abs(encoderSignLeft)==1 && abs(encoderSignRight)==1;
}

double metresPerDegree(){
  return PI*wheelDiameter/360.0;
}

double travelCm(double right,double left){
  return (fabs(odomThetaRight-right)+fabs(odomThetaLeft-left))*metresPerDegree()*50.0;
}

bool wheelProfileReady(){
  return profileHardwareVerified && profileL.valid() && profileR.valid();
}

void resetVelocityControl(){
  velocityPIL.reset();
  velocityPIR.reset();
  targetL = targetR = 0.0;
  stallL = stallR = reverseL = reverseR = 0;
}

void holdPosition(){
  resetVelocityControl();
  lastMotionTime = 0;
  pwmR = pwmL = speedStop;

  if(servoRight.attached())
    servoRight.writeMicroseconds(speedStop);

  if(servoLeft.attached())
    servoLeft.writeMicroseconds(speedStop);
}

void motorsStop(const char* reason){
  running = false;
  visionMode = 0;
  visionValid = false;
  recoveryStart = 0;
  lastVisionTime = 0;
  linearVelocity = angularVelocity = 0.0;
  obstacleAwaitingVision = true;

  holdPosition();

  if(reason) Serial.println(reason);
  Serial.println("#STOP");
}

void motorsStop(){
  motorsStop(nullptr);
}

void holdVision(){
  visionValid = false;
  visionMode = 4;
  holdPosition();
}

bool obstacleFresh(){
  return lastObstacleTime!=0 &&
         millis()-lastObstacleTime<obstacleTimeout;
}

bool obstacleReady(){
  return !obstacleBlocked &&
         !obstacleAwaitingVision &&
         obstacleFresh();
}

bool sensorsFresh(){
  unsigned long now = millis();
  return geometryReady() && encoderValid && encoderReady &&
         lastEncoderTime!=0 && now-lastEncoderTime<encoderTimeout &&
         lastVisionTime!=0 && now-lastVisionTime<visionHoldTimeout;
}

bool recoveryReady(){
  return recoveryStart && millis()-recoveryStart<recoveryTimeout &&
         travelCm(recoveryRight,recoveryLeft)<recoveryDistanceCm;
}

// Shared encoder acquisition
bool readFeedback(int pin,
                  unsigned long &high,
                  unsigned long &low,
                  unsigned long &cycle,
                  double &theta){

  unsigned long start = micros();

  for(int i=0;i<8;i++){
    high = pulseIn(pin,HIGH,ENCODER_TIMEOUT_US);
    low = pulseIn(pin,LOW,ENCODER_TIMEOUT_US);
    cycle = high+low;

    if(high>0 && low>0 &&
       cycle>=950 && cycle<=1200){

      double duty = high*100.0/cycle;
      theta = 359.0-((duty-2.9)*360.0)/(97.1-2.9+1);

      return true;
    }

    if(micros()-start>=12000) break;
  }

  return false;
}

bool calculateThetaRight(){
  return readFeedback(
    pinFeedbackRight,
    highRight,
    lowRight,
    cycleTimeRight,
    thetaRight
  );
}

bool calculateThetaLeft(){
  return readFeedback(
    pinFeedbackLeft,
    highLeft,
    lowLeft,
    cycleTimeLeft,
    thetaLeft
  );
}

void updateOdometry(){
  deltaThetaRight = wrap180(thetaRight-thetaRightP);
  deltaThetaLeft = wrap180(thetaLeft-thetaLeftP);
  odomThetaRight += deltaThetaRight;
  odomThetaLeft += deltaThetaLeft;
  thetaRightP = thetaRight;
  thetaLeftP = thetaLeft;
}

// Reset only after persistent encoder failure
void resetEncoder(){
  bool hadEncoder = lastEncoderTime!=0;

  encoderValid = false;
  encoderReady = false;
  lastEncoderTime = 0;
  velocityL = velocityR = 0.0;

  if(running)
    motorsStop("#ERROR,Encoder timeout");

  if(hadEncoder)
    Serial.println("#ODOM_RESET");
}

// Rate-limited encoder diagnostics
void reportEncoderFailure(bool rightOK,bool leftOK){
  static unsigned long lastWarning = 0;
  unsigned long now = millis();

  if(lastWarning!=0 && now-lastWarning<250) return;

  lastWarning = now;

  if(!rightOK){
    Serial.print("#ENC_FAIL,R,");
    Serial.print(highRight);
    Serial.print(",");
    Serial.print(lowRight);
    Serial.print(",");
    Serial.println(cycleTimeRight);
  }

  if(!leftOK){
    Serial.print("#ENC_FAIL,L,");
    Serial.print(highLeft);
    Serial.print(",");
    Serial.print(lowLeft);
    Serial.print(",");
    Serial.println(cycleTimeLeft);
  }
}

// Encoder sampling and velocity estimation
double sampleEncoders(){
  double oldRight = thetaRight;
  double oldLeft = thetaLeft;

  bool rightOK = calculateThetaRight();
  bool leftOK = calculateThetaLeft();

  encoderValid = rightOK && leftOK;

  if(!encoderValid){
    thetaRight = oldRight;
    thetaLeft = oldLeft;

    if(running) holdPosition();

    reportEncoderFailure(rightOK,leftOK);
    return 0.0;
  }

  unsigned long now = millis();

  if(lastEncoderTime!=0 &&
     now-lastEncoderTime>=encoderTimeout){
    resetEncoder();
  }

  encoderValid = true;

  // Initialize angle reference
  if(lastEncoderTime==0){
    thetaRightP = thetaRight;
    thetaLeftP = thetaLeft;

    velocityL = velocityR = 0.0;
    resetVelocityControl();

    encoderReady = false;
    lastEncoderTime = now;

    return 0.0;
  }

  double dt = (now-lastEncoderTime)/1000.0;

  if(dt<=0.0) return 0.0;

  updateOdometry();

  if(geometryReady()){
    double dl = encoderSignLeft*deltaThetaLeft*metresPerDegree();
    double dr = encoderSignRight*deltaThetaRight*metresPerDegree();
    double alpha = dt/(.06+dt);
    velocityL += alpha*(dl/dt-velocityL);
    velocityR += alpha*(dr/dt-velocityR);
  }
  else{
    velocityL = velocityR = 0.0;
  }
  encoderReady = true;
  lastEncoderTime = now;
  return dt;
}

// Central watchdog
void checkWatchdogs(){
  unsigned long now = millis();

  if(lastEncoderTime!=0 &&
     now-lastEncoderTime>=encoderTimeout){
    resetEncoder();
  }

  if(!running) return;

  if(!obstacleFresh()){
    obstacleBlocked = true;
    obstacleAwaitingVision = true;

    motorsStop("#ERROR,Obstacle communication timeout");
    return;
  }

  if(lastVisionTime==0 ||
     now-lastVisionTime>=visionStopTimeout){
    motorsStop("#ERROR,Vision timeout");
    return;
  }

  if(now-lastVisionTime>=visionHoldTimeout){
    if(visionValid || visionMode!=4){
      holdVision();
      Serial.println("#VISION_HOLD");
    }
    return;
  }

  if(visionMode==3 && !recoveryReady()){
    holdVision();
    Serial.println("#RECOVERY_LIMIT");
  }
}

bool parseNumber(char* text,double &value){
  char* end;
  value = strtod(text,&end);

  return end!=text && *end=='\0' && isfinite(value);
}

void invalidateObstaclePacket(){
  obstacleBlocked = true;
  obstacleAwaitingVision = true;
  lastObstacleTime = 0;

  if(running){
    motorsStop("#ERROR,Invalid obstacle packet");
  }
  else{
    holdPosition();
    Serial.println("#ERROR,Invalid obstacle packet");
  }
}

void processObstaclePacket(){
  bool blocked = strcmp(packetBuffer,"O,1")==0;

  if(!blocked && strcmp(packetBuffer,"O,0")!=0){
    invalidateObstaclePacket();
    return;
  }

  if(!obstacleFresh()){
    obstacleBlocked = true;
    obstacleAwaitingVision = true;

    if(running)
      motorsStop("#ERROR,Obstacle communication timeout");
  }

  lastObstacleTime = millis();

  if(blocked){
    bool changed = !obstacleBlocked;

    obstacleBlocked = true;
    obstacleAwaitingVision = true;

    if(running) holdPosition();

    if(changed)
      Serial.println("#OBSTACLE_HOLD");
  }
  else if(obstacleBlocked){
    obstacleBlocked = false;
    obstacleAwaitingVision = true;

    Serial.println("#OBSTACLE_CLEAR");
  }
}

void invalidMotionPacket(){
  if(running || visionValid)
    motorsStop("#ERROR,Invalid motion packet");
}

// D,valid,omega,v,mode,diameter,base,signL,signR
void processPacket(){
  if(packetBuffer[0]=='O'){
    processObstaclePacket();
    return;
  }
  if(packetBuffer[0]!='D') return;
  char* fields[9];
  int count = 1;
  fields[0] = packetBuffer;
  for(char* p=packetBuffer;*p;p++){
    if(*p==','){
      if(count>=9){
        invalidMotionPacket();
        return;
      }
      *p = '\0';
      fields[count++] = p+1;
    }
  }
  if(count!=9 || strcmp(fields[0],"D")!=0){
    invalidMotionPacket();
    return;
  }
  double valid,omega,v,mode,diameter,base,signL,signR;
  if(!parseNumber(fields[1],valid) || !parseNumber(fields[2],omega) ||
     !parseNumber(fields[3],v) || !parseNumber(fields[4],mode) ||
     !parseNumber(fields[5],diameter) || !parseNumber(fields[6],base) ||
     !parseNumber(fields[7],signL) || !parseNumber(fields[8],signR) ||
     (valid!=0 && valid!=1)){
    invalidMotionPacket();
    return;
  }
  if(valid==0 && mode==0){
    if(running || visionValid) motorsStop();
    return;
  }
  if(valid==0 && mode==4){
    lastVisionTime = millis();
    holdVision();
    return;
  }
  // Retain physical plausibility, not navigation tuning limits.
  if(valid!=1 || (mode!=1 && mode!=2 && mode!=3) ||
   v<=0 || diameter<=0 || base<=0 ||
   (signL!=1 && signL!=-1) ||
   (signR!=1 && signR!=-1)){
    invalidMotionPacket();
    return;
  }
  bool predicted = mode==3;
  if(predicted && !running){
    invalidMotionPacket();
    return;
  }
  bool geometryChanged = wheelDiameter!=diameter || wheelBase!=base ||
                         encoderSignLeft!=(int)signL || encoderSignRight!=(int)signR;
  if(running && geometryChanged){
    motorsStop("#ERROR,Robot geometry changed");
    return;
  }
  if(geometryChanged){
    wheelDiameter = diameter;
    wheelBase = base;
    encoderSignLeft = (int)signL;
    encoderSignRight = (int)signR;
    velocityL = velocityR = 0.0;
    resetVelocityControl();
  }
  bool recoveringVision = visionMode==4 && running;
  unsigned long now = millis();
  lastVisionTime = now;
  if(predicted){
    if(!recoveryStart){
      recoveryStart = now;
      recoveryRight = odomThetaRight;
      recoveryLeft = odomThetaLeft;
      Serial.println("#LANE_RECOVERY");
    }
    if(!recoveryReady() || !obstacleReady()){
      holdVision();
      return;
    }
  }
  else{
    if(recoveryStart && running) Serial.println("#LANE_RECOVERED");
    recoveryStart = 0;
    if(!obstacleBlocked && obstacleFresh()) obstacleAwaitingVision = false;
  }
  visionMode = (int)mode;
  visionValid = true;
  linearVelocity = v;
  angularVelocity = omega;
  if(recoveringVision) Serial.println("#VISION_RECOVERED");
}

void readSerial(){
  int count = 0;

  while(Serial.available() && count++<128){
    char c = Serial.read();

    // Manual stop
    if(c=='s'){
      motorsStop();

      packetIndex = 0;
      packetOverflow = false;

      return;
    }

    // Start command
    if(packetIndex==0 && !packetOverflow &&
       (c=='a' || c=='b')){

      if(running) continue;

      if(!wheelProfileReady()){
        Serial.println("#ERROR,Wheel calibration invalid");
        continue;
      }

      if(sensorsFresh() && visionValid &&
         (visionMode==1 || visionMode==2) &&
         obstacleReady()){

        recoveryStart = 0;
        holdPosition();
        running = true;

        Serial.println("#START");
      }
      else{
        Serial.print("#START_REJECT, sensors=");
        Serial.print(sensorsFresh());

        Serial.print(", vision=");
        Serial.print(visionValid);

        Serial.print(", mode=");
        Serial.print(visionMode);

        Serial.print(", obstacle=");
        Serial.println(obstacleReady());
      }

      continue;
    }

    if(c=='\n' || c=='\r'){
      if(packetIndex>0 && !packetOverflow){
        packetBuffer[packetIndex] = '\0';
        processPacket();
      }
      else if(packetOverflow){
        if(packetBuffer[0]=='O') invalidateObstaclePacket();
        else if(packetBuffer[0]=='D') invalidMotionPacket();
      }

      packetIndex = 0;
      packetOverflow = false;

      continue;
    }

    if(packetOverflow) continue;

    if(packetIndex==0 &&
       c!='D' && c!='O') continue;

    if(packetIndex<sizeof(packetBuffer)-1){
      packetBuffer[packetIndex++] = c;
    }
    else{
      packetOverflow = true;
    }
  }
}

bool wheelFault(double target,double measured,
                unsigned long &stall,
                unsigned long &reverse){

  unsigned long now = millis();

  if(target>=.015 && fabs(measured)<.002){
    if(!stall) stall = now;
    else if(now-stall>=900) return true;
  }
  else stall = 0;

  if(target>.005 && measured<-.003){
    if(!reverse) reverse = now;
    else if(now-reverse>=200) return true;
  }
  else reverse = 0;

  return false;
}

// Wheel velocity PI controller
void move(double dt){
  double v = linearVelocity;
  double omega = angularVelocity*PI/180.0;
  double rateLimit = 1.8*v/wheelBase;
  omega = constrain(omega,-rateLimit,rateLimit);

  double capL = profileL.cap;
  double capR = profileR.cap;
  double vl,vr;

  if(!wheel_velocity::targets(
      v,omega,wheelBase,
      profileL,profileR,
      capL,capR,vl,vr)){

    motorsStop("#ERROR,Invalid wheel targets");
    return;
  }

  // Acceleration limiting
  double change = max(
    fabs(vl-targetL),
    fabs(vr-targetR)
  );

  double fraction = change>0 ?
                    min(1.0,.30*dt/change) : 1.0;

  targetL += fraction*(vl-targetL);
  targetR += fraction*(vr-targetR);



  if(wheelFault(targetL,velocityL,stallL,reverseL) ||
     wheelFault(targetR,velocityR,stallR,reverseR)){

    motorsStop("#ERROR,Wheel stalled or reversed");
    return;
  }

  double effortL = velocityPIL.update(
    profileL,targetL,velocityL,dt,capL
  );

  double effortR = velocityPIR.update(
    profileR,targetR,velocityR,dt,capR
  );

  int desiredL = speedStop+(int)round(effortL);
  int desiredR = speedStop-(int)round(effortR);

  int step = max(1,(int)round(180.0*dt));

  pwmL += constrain(desiredL-pwmL,-step,step);
  pwmR += constrain(desiredR-pwmR,-step,step);

  pwmL = constrain(
    pwmL,speedStop,speedStop+(int)capL
  );

  pwmR = constrain(
    pwmR,speedStop-(int)capR,speedStop
  );

  // Detect persistent lack of movement
  if(lastMotionTime==0){
    lastMotionTime = millis();
    lastMotionThetaR = odomThetaRight;
    lastMotionThetaL = odomThetaLeft;
  }
  if(millis()-lastMotionTime>=1200){
    if(travelCm(lastMotionThetaR,lastMotionThetaL)<.5){
      motorsStop("#ERROR,Movement unavailable");
      return;
    }
    lastMotionTime = millis();
    lastMotionThetaR = odomThetaRight;
    lastMotionThetaL = odomThetaLeft;
  }

  servoRight.writeMicroseconds(pwmR);
  servoLeft.writeMicroseconds(pwmL);
}

void printEncoder(){
  Serial.print("#ENC,");
  Serial.print(lastEncoderTime);
  Serial.print(",");
  Serial.print(odomThetaRight,4);
  Serial.print(",");
  Serial.print(odomThetaLeft,4);
  Serial.print(",");

  Serial.println(
    !running ? "STOPPED" :
    (visionValid && obstacleReady() &&
     sensorsFresh()) ? "RUNNING" : "HOLD"
  );
}

void printInfos(){
  Serial.print("#VEL,");
  Serial.print(targetL,4);
  Serial.print(",");
  Serial.print(targetR,4);
  Serial.print(",");
  Serial.print(velocityL,4);
  Serial.print(",");
  Serial.print(velocityR,4);
  Serial.print(",");
  Serial.print(pwmL);
  Serial.print(",");
  Serial.println(pwmR);

  Serial.print(thetaRight);
  Serial.print(",");
  Serial.print(thetaLeft);
  Serial.print(",");
  Serial.print(deltaThetaRight);
  Serial.print(",");
  Serial.print(deltaThetaLeft);
  Serial.print(",");
  Serial.print(odomThetaRight);
  Serial.print(",");
  Serial.print(odomThetaLeft);
  Serial.print(",");
  Serial.print(odomThetaRight*metresPerDegree()*100.0);
  Serial.print(",");
  Serial.println(odomThetaLeft*metresPerDegree()*100.0);
}

void setup(){
  Serial.begin(115200);

  pinMode(pinFeedbackRight,INPUT);
  pinMode(pinFeedbackLeft,INPUT);

  servoRight.writeMicroseconds(speedStop);
  servoLeft.writeMicroseconds(speedStop);

  servoRight.attach(pinControlRight);
  servoLeft.attach(pinControlLeft);

  holdPosition();
}

void loop(){
  checkWatchdogs();
  readSerial();

  if(millis()-sampleT>=20){
    sampleT = millis();

    double dt = sampleEncoders();

    if(dt>0.0 && running && visionValid &&
       sensorsFresh() && obstacleReady()){
      move(dt);
    }

    if(encoderValid && encoderReady &&
       millis()-odomPrintT>=50){

      odomPrintT = millis();
      printEncoder();
    }
  }

  if(millis()-printT>=1000){
    printT = millis();
    printInfos();
  }
}
