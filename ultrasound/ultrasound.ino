#include <Servo.h>

Servo myservo;

const int trigPin = 9;
const int echoPin = 10;
const int servoPin = 4;

const int minAngle = 10;
const int maxAngle = 170;
const int angleStep = 10;
const int settlingTime = 70;

const float stopDistance = 30.0;
const float resumeDistance = 35.0;

const unsigned long heartbeatTimeout = 1500;

const float slope = 0.988593;
const float offset = 0.075130;

const int samples = 8;
const float distances[samples] = {5, 20, 40, 60, 65, 80, 100, 150};
const float variances[samples] = {
  0.002356, 0.001256, 0.022639, 0.041715,
  0.033883, 0.250141, 0.392338, 0.321790
};

enum State { IDLE, SCANNING, OBSTACLE_HOLD };
enum Measurement { NEAR, CLEAR, BETWEEN };

State state = IDLE;
int pos = 90;
int direction = 1;
int clearCount = 0;
unsigned long lastHeartbeat = 0;

void setup() {
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
  digitalWrite(trigPin, LOW);
  Serial.begin(9600);
  myservo.attach(servoPin);
  myservo.write(pos);
  delay(1000);
}

float calibrateDistance(float rawCm) {
  return (rawCm - offset) / slope;
}

float calculateVariance(float distance) {
  for (int i = 0; i < samples - 1; i++) {
    if (distance >= distances[i] && distance <= distances[i + 1]) {
      float ratio = (distance - distances[i]) / (distances[i + 1] - distances[i]);
      float rawVariance = variances[i] + ratio * (variances[i + 1] - variances[i]);
      return rawVariance / (slope * slope);
    }
  }
  return -1.0;
}

void stopScanning() {
  state = IDLE;
  pos = 90;
  direction = 1;
  clearCount = 0;
  myservo.write(pos);
}

void readCommand() {
  while (Serial.available()) {
    char command = Serial.read();
    if (command == 'a') {
      lastHeartbeat = millis();
      if (state == IDLE) state = SCANNING;
    } else if (command == 'h' && state != IDLE) {
      lastHeartbeat = millis();
    } else if (command == 's') {
      stopScanning();
    }
  }
}

int printResult(const char* status, int result) {
  Serial.print(status);
  Serial.print(",");
  if (result == NEAR) Serial.println("NEAR");
  else if (result == CLEAR) Serial.println("CLEAR");
  else Serial.println("BETWEEN");
  return result;
}

int measureDistance(int angle) {
  delay(settlingTime);

  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 30000);

  Serial.print(angle);
  Serial.print(",");

  if (duration == 0) {
    Serial.print("NA,NA,NA,");
    return printResult("NO_ECHO", CLEAR);
  }

  float distancecm = duration * 0.034 / 2.0;
  Serial.print(distancecm, 2);
  Serial.print(",");

  if (distancecm < 2.0 || distancecm > 400.0) {
    Serial.print("NA,NA,");
    return printResult("INVALID", distancecm < 2.0 ? NEAR : CLEAR);
  }

  float correctedDistance = calibrateDistance(distancecm);
  float variance = calculateVariance(correctedDistance);

  if (variance < 0.0) {
    Serial.print("NA,NA,");
    return printResult("OUT_OF_MODEL", distancecm <= stopDistance ? NEAR : CLEAR);
  }

  Serial.print(correctedDistance, 2);
  Serial.print(",");
  Serial.print(variance, 6);
  Serial.print(",");

  float lowerDistance = correctedDistance - 3.0 * sqrt(variance);
  if (lowerDistance <= stopDistance) return printResult("OK", NEAR);
  if (lowerDistance > resumeDistance) return printResult("OK", CLEAR);
  return printResult("OK", BETWEEN);
}

void loop() {
  readCommand();

  if (state != IDLE && millis() - lastHeartbeat >= heartbeatTimeout) {
    stopScanning();
  }

  if (state == IDLE) {
    delay(5);
    return;
  }

  int result = measureDistance(pos);

  if (state == SCANNING && result == NEAR) {
    state = OBSTACLE_HOLD;
    clearCount = 0;
  } else if (state == OBSTACLE_HOLD) {
    clearCount = (result == CLEAR) ? clearCount + 1 : 0;

    if (clearCount >= 3) {
      state = SCANNING;
      clearCount = 0;
    }
  }

  if (state == SCANNING) {
    if (pos >= maxAngle) direction = -1;
    else if (pos <= minAngle) direction = 1;
    pos += direction * angleStep;
    myservo.write(pos);
  }
}