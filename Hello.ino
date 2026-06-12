/*
  Autonomous Delivery Robot ECU Prototype
  Board target: Arduino UNO Q by Qualcomm, Arduino sketch side

  Hardware:
  - 4 VL53L0X lidar sensors with XSHUT address assignment
  - HG7881 motor driver: left pair and right pair channels
  - 4 DC motors: two left motors share left channel, two right motors share right channel
  - Steering servo
  - 2 downward ultrasonic sensors for water depth estimation
  - Python sends high-level commands over Serial

  Required libraries:
  - Adafruit_VL53L0X
  - Servo
*/

#include <Wire.h>
#include <Servo.h>
#include <Adafruit_VL53L0X.h>

#if defined(__AVR__)
  #include <avr/wdt.h>
#endif

const int FRONT_XSHUT_PIN = 2;
const int REAR_XSHUT_PIN = 3;
const int LEFT_XSHUT_PIN = 4;
const int RIGHT_XSHUT_PIN = 7;

const int LEFT_MOTOR_FORWARD_PIN = 5;
const int LEFT_MOTOR_REVERSE_PIN = 6;
const int RIGHT_MOTOR_FORWARD_PIN = 10;
const int RIGHT_MOTOR_REVERSE_PIN = 11;

const int STEERING_SERVO_PIN = 9;

const int LEFT_WATER_TRIG_PIN = 8;
const int LEFT_WATER_ECHO_PIN = 12;
const int RIGHT_WATER_TRIG_PIN = A1;
const int RIGHT_WATER_ECHO_PIN = A2;

const int BATTERY_PIN = A0;

const uint8_t FRONT_LIDAR_ADDRESS = 0x30;
const uint8_t REAR_LIDAR_ADDRESS = 0x31;
const uint8_t LEFT_LIDAR_ADDRESS = 0x32;
const uint8_t RIGHT_LIDAR_ADDRESS = 0x33;

Adafruit_VL53L0X frontLidar = Adafruit_VL53L0X();
Adafruit_VL53L0X rearLidar = Adafruit_VL53L0X();
Adafruit_VL53L0X leftLidar = Adafruit_VL53L0X();
Adafruit_VL53L0X rightLidar = Adafruit_VL53L0X();

Servo steeringServo;

const int SERVO_CENTER_DEGREES = 90;
const int SERVO_SMALL_LEFT_DEGREES = 72;
const int SERVO_SMALL_RIGHT_DEGREES = 108;
const int SERVO_SHARP_LEFT_DEGREES = 52;
const int SERVO_SHARP_RIGHT_DEGREES = 128;

const int SPEED_STOP = 0;
const int SPEED_10 = 10;
const int SPEED_30 = 30;
const int SPEED_50 = 50;
const int SPEED_70 = 70;
const int SPEED_90 = 90;
const int SPEED_100 = 100;

const int FRONT_DANGER_CM = 22;
const int FRONT_VERY_CLOSE_CM = 40;
const int FRONT_SLOW_CM = 80;
const int SIDE_CLOSE_CM = 28;
const int SIDE_PREFERRED_CM = 45;
const int REAR_DANGER_CM = 25;

const float DRY_GROUND_DISTANCE_CM = 16.0;
const float WATER_SLOW_DEPTH_CM = 4.0;
const float WATER_UNSAFE_DEPTH_CM = 9.0;

const int LOW_BATTERY_ADC = 620;
const int CRITICAL_BATTERY_ADC = 560;

const unsigned long SENSOR_READ_INTERVAL_MS = 50;
const unsigned long MOTOR_UPDATE_INTERVAL_MS = 30;
const unsigned long STATUS_PRINT_INTERVAL_MS = 250;
const unsigned long TURN_HOLD_MS = 750;
const unsigned long COMMAND_SLOW_TIMEOUT_MS = 600;
const unsigned long COMMAND_STOP_TIMEOUT_MS = 1800;
const unsigned long PASSING_VEHICLE_SLOW_MS = 900;
const unsigned long STOP_GO_RECHECK_MS = 700;

const int ACCEL_STEP_PERCENT = 3;
const int BRAKE_STEP_PERCENT = 8;

String latestCommand = "STOP";

int frontDistanceCm = 999;
int rearDistanceCm = 999;
int leftDistanceCm = 999;
int rightDistanceCm = 999;

bool frontLidarOk = false;
bool rearLidarOk = false;
bool leftLidarOk = false;
bool rightLidarOk = false;

float leftWaterDepthCm = 0.0;
float rightWaterDepthCm = 0.0;
bool leftWaterOk = false;
bool rightWaterOk = false;

int currentSpeedPercent = 0;
int targetSpeedPercent = 0;
int steeringTargetDegrees = SERVO_CENTER_DEGREES;

bool emergencyStopActive = true;
bool lowBatteryMode = false;
bool criticalBatteryMode = false;

unsigned long lastCommandTimeMs = 0;
unsigned long lastSensorReadMs = 0;
unsigned long lastMotorUpdateMs = 0;
unsigned long lastStatusPrintMs = 0;
unsigned long turnReturnTimeMs = 0;
unsigned long passingVehicleSlowUntilMs = 0;
unsigned long stopGoWaitUntilMs = 0;
unsigned long leftPassingStartMs = 0;
unsigned long rightPassingStartMs = 0;
bool leftPassingNearSeen = false;
bool rightPassingNearSeen = false;

int lastFrontDistanceCm = 999;
int lastLeftDistanceCm = 999;
int lastRightDistanceCm = 999;

int clampPercent(int value) {
  if (value < -100) return -100;
  if (value > 100) return 100;
  return value;
}

bool isDistanceValid(int distanceCm) {
  return distanceCm > 0 && distanceCm < 900;
}

// Stop both HG7881 channels immediately.
void stopMotorsNow() {
  analogWrite(LEFT_MOTOR_FORWARD_PIN, 0);
  analogWrite(LEFT_MOTOR_REVERSE_PIN, 0);
  analogWrite(RIGHT_MOTOR_FORWARD_PIN, 0);
  analogWrite(RIGHT_MOTOR_REVERSE_PIN, 0);
  currentSpeedPercent = 0;
}

// Drive one HG7881 channel. Positive is forward, negative is reverse.
void driveMotorChannel(int forwardPin, int reversePin, int speedPercent) {
  int limitedSpeed = clampPercent(speedPercent);
  int pwmValue = map(abs(limitedSpeed), 0, 100, 0, 255);

  if (limitedSpeed > 0) {
    analogWrite(forwardPin, pwmValue);
    analogWrite(reversePin, 0);
  } else if (limitedSpeed < 0) {
    analogWrite(forwardPin, 0);
    analogWrite(reversePin, pwmValue);
  } else {
    analogWrite(forwardPin, 0);
    analogWrite(reversePin, 0);
  }
}

// Apply speed with a small steering mix.
void driveRobot(int speedPercent, int steeringDegrees) {
  int steeringError = steeringDegrees - SERVO_CENTER_DEGREES;
  int steeringMix = map(abs(steeringError), 0, 45, 0, 28);
  int leftSpeed = speedPercent;
  int rightSpeed = speedPercent;

  if (steeringError < -3) {
    leftSpeed -= steeringMix;
    rightSpeed += steeringMix;
  } else if (steeringError > 3) {
    leftSpeed += steeringMix;
    rightSpeed -= steeringMix;
  }

  driveMotorChannel(LEFT_MOTOR_FORWARD_PIN, LEFT_MOTOR_REVERSE_PIN, clampPercent(leftSpeed));
  driveMotorChannel(RIGHT_MOTOR_FORWARD_PIN, RIGHT_MOTOR_REVERSE_PIN, clampPercent(rightSpeed));
}

// Read one VL53L0X sensor safely.
int readLidarCm(Adafruit_VL53L0X &sensor, bool &sensorOk) {
  VL53L0X_RangingMeasurementData_t measure;
  sensor.rangingTest(&measure, false);

  if (measure.RangeStatus == 4 || measure.RangeMilliMeter == 0 || measure.RangeMilliMeter > 2000) {
    sensorOk = false;
    return 999;
  }

  int distanceCm = (int)(measure.RangeMilliMeter / 10);
  sensorOk = isDistanceValid(distanceCm);
  return distanceCm;
}

// Read ultrasonic distance in centimeters.
float readUltrasonicDistanceCm(int trigPin, int echoPin, bool &sensorOk) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  unsigned long duration = pulseIn(echoPin, HIGH, 25000UL);
  if (duration == 0) {
    sensorOk = false;
    return 999.0;
  }

  sensorOk = true;
  return duration / 58.0;
}

// Convert downward ultrasonic reading into estimated water depth.
float estimateWaterDepthCm(float measuredDistanceCm, bool sensorOk) {
  if (!sensorOk || measuredDistanceCm > 200.0) return 0.0;
  float waterDepth = DRY_GROUND_DISTANCE_CM - measuredDistanceCm;
  if (waterDepth < 0.0) waterDepth = 0.0;
  return waterDepth;
}

// Read all local sensors.
void readSensors() {
  unsigned long nowMs = millis();
  if (nowMs - lastSensorReadMs < SENSOR_READ_INTERVAL_MS) return;
  lastSensorReadMs = nowMs;

  lastFrontDistanceCm = frontDistanceCm;
  lastLeftDistanceCm = leftDistanceCm;
  lastRightDistanceCm = rightDistanceCm;

  frontDistanceCm = readLidarCm(frontLidar, frontLidarOk);
  rearDistanceCm = readLidarCm(rearLidar, rearLidarOk);
  leftDistanceCm = readLidarCm(leftLidar, leftLidarOk);
  rightDistanceCm = readLidarCm(rightLidar, rightLidarOk);

  float leftWaterDistanceCm = readUltrasonicDistanceCm(LEFT_WATER_TRIG_PIN, LEFT_WATER_ECHO_PIN, leftWaterOk);
  float rightWaterDistanceCm = readUltrasonicDistanceCm(RIGHT_WATER_TRIG_PIN, RIGHT_WATER_ECHO_PIN, rightWaterOk);

  leftWaterDepthCm = estimateWaterDepthCm(leftWaterDistanceCm, leftWaterOk);
  rightWaterDepthCm = estimateWaterDepthCm(rightWaterDistanceCm, rightWaterOk);

  int batteryValue = analogRead(BATTERY_PIN);
  lowBatteryMode = batteryValue < LOW_BATTERY_ADC;
  criticalBatteryMode = batteryValue < CRITICAL_BATTERY_ADC;
}

// Detect far-near-far changes that often mean a passing vehicle.
void detectPassingVehicle() {
  unsigned long nowMs = millis();
  bool frontClearing = lastFrontDistanceCm < FRONT_SLOW_CM && frontDistanceCm > FRONT_SLOW_CM;

  if (lastLeftDistanceCm > 100 && leftDistanceCm < SIDE_CLOSE_CM) {
    leftPassingNearSeen = true;
    leftPassingStartMs = nowMs;
  }
  if (lastRightDistanceCm > 100 && rightDistanceCm < SIDE_CLOSE_CM) {
    rightPassingNearSeen = true;
    rightPassingStartMs = nowMs;
  }

  if (leftPassingNearSeen && leftDistanceCm > 100 && nowMs - leftPassingStartMs < 1600) {
    passingVehicleSlowUntilMs = nowMs + PASSING_VEHICLE_SLOW_MS;
    leftPassingNearSeen = false;
  }
  if (rightPassingNearSeen && rightDistanceCm > 100 && nowMs - rightPassingStartMs < 1600) {
    passingVehicleSlowUntilMs = nowMs + PASSING_VEHICLE_SLOW_MS;
    rightPassingNearSeen = false;
  }
  if (frontClearing) {
    passingVehicleSlowUntilMs = nowMs + PASSING_VEHICLE_SLOW_MS;
  }

  if (leftPassingNearSeen && nowMs - leftPassingStartMs >= 1600) leftPassingNearSeen = false;
  if (rightPassingNearSeen && nowMs - rightPassingStartMs >= 1600) rightPassingNearSeen = false;
}

// Parse commands sent by Python.
void readSerialCommand() {
  while (Serial.available() > 0) {
    String incomingCommand = Serial.readStringUntil('\n');
    incomingCommand.trim();

    if (incomingCommand == "STOP" || incomingCommand == "GO" || incomingCommand == "SLOW" ||
        incomingCommand == "LEFT" || incomingCommand == "RIGHT" ||
        incomingCommand == "SHARP_LEFT" || incomingCommand == "SHARP_RIGHT" ||
        incomingCommand == "GPS_LEFT" || incomingCommand == "GPS_RIGHT" ||
        incomingCommand == "GPS_STRAIGHT" || incomingCommand == "PEDESTRIAN" ||
        incomingCommand == "ANIMAL" || incomingCommand == "TRAFFIC" || incomingCommand == "EMERGENCY") {
      latestCommand = incomingCommand;
      lastCommandTimeMs = millis();
    }
  }
}

// Set steering angle and optionally return to center later.
void setSteeringForTurn(int angleDegrees, bool returnToCenter) {
  steeringTargetDegrees = angleDegrees;
  steeringServo.write(steeringTargetDegrees);
  if (returnToCenter) turnReturnTimeMs = millis() + TURN_HOLD_MS;
}

// Return the servo to center after a timed turn.
void updateSteeringReturn() {
  if (turnReturnTimeMs > 0 && millis() > turnReturnTimeMs) {
    steeringTargetDegrees = SERVO_CENTER_DEGREES;
    steeringServo.write(steeringTargetDegrees);
    turnReturnTimeMs = 0;
  }
}

// Convert Python command into a base speed.
int commandToBaseSpeed(String commandName) {
  if (commandName == "GO") return SPEED_70;
  if (commandName == "GPS_STRAIGHT") return SPEED_50;
  if (commandName == "SLOW") return SPEED_30;
  if (commandName == "LEFT" || commandName == "RIGHT") return SPEED_30;
  if (commandName == "SHARP_LEFT" || commandName == "SHARP_RIGHT") return SPEED_10;
  if (commandName == "GPS_LEFT" || commandName == "GPS_RIGHT") return SPEED_30;
  if (commandName == "TRAFFIC") return SPEED_10;
  if (commandName == "PEDESTRIAN") return SPEED_10;
  if (commandName == "ANIMAL") return SPEED_10;
  return SPEED_STOP;
}

// Convert Python command into steering.
void commandToSteering(String commandName) {
  if (commandName == "LEFT" || commandName == "GPS_LEFT") {
    setSteeringForTurn(SERVO_SMALL_LEFT_DEGREES, true);
  } else if (commandName == "RIGHT" || commandName == "GPS_RIGHT") {
    setSteeringForTurn(SERVO_SMALL_RIGHT_DEGREES, true);
  } else if (commandName == "SHARP_LEFT") {
    setSteeringForTurn(SERVO_SHARP_LEFT_DEGREES, true);
  } else if (commandName == "SHARP_RIGHT") {
    setSteeringForTurn(SERVO_SHARP_RIGHT_DEGREES, true);
  } else if (commandName == "GPS_STRAIGHT" || commandName == "GO" || commandName == "SLOW") {
    if (turnReturnTimeMs == 0) {
      steeringTargetDegrees = SERVO_CENTER_DEGREES;
      steeringServo.write(steeringTargetDegrees);
    }
  }
}

// Front lidar controls speed. Side lidars maintain clearance.
void applyObstacleAvoidance(int &allowedSpeedPercent) {
  if (!frontLidarOk) allowedSpeedPercent = min(allowedSpeedPercent, SPEED_30);

  if (frontLidarOk && frontDistanceCm < FRONT_DANGER_CM) {
    allowedSpeedPercent = SPEED_STOP;
    emergencyStopActive = true;
    return;
  }

  if (frontLidarOk && frontDistanceCm < FRONT_VERY_CLOSE_CM) {
    allowedSpeedPercent = min(allowedSpeedPercent, SPEED_10);
    if (leftLidarOk && rightLidarOk) {
      if (leftDistanceCm > rightDistanceCm + 10) setSteeringForTurn(SERVO_SMALL_LEFT_DEGREES, true);
      else if (rightDistanceCm > leftDistanceCm + 10) setSteeringForTurn(SERVO_SMALL_RIGHT_DEGREES, true);
    }
  } else if (frontLidarOk && frontDistanceCm < FRONT_SLOW_CM) {
    allowedSpeedPercent = min(allowedSpeedPercent, SPEED_30);
  }

  if (leftLidarOk && leftDistanceCm < SIDE_CLOSE_CM && rightDistanceCm > SIDE_PREFERRED_CM) {
    steeringTargetDegrees = SERVO_SMALL_RIGHT_DEGREES;
    steeringServo.write(steeringTargetDegrees);
    allowedSpeedPercent = min(allowedSpeedPercent, SPEED_30);
  }

  if (rightLidarOk && rightDistanceCm < SIDE_CLOSE_CM && leftDistanceCm > SIDE_PREFERRED_CM) {
    steeringTargetDegrees = SERVO_SMALL_LEFT_DEGREES;
    steeringServo.write(steeringTargetDegrees);
    allowedSpeedPercent = min(allowedSpeedPercent, SPEED_30);
  }
}

// Slow, search, or stop based on water depth.
void applyFloodLogic(int &allowedSpeedPercent) {
  bool leftDeep = leftWaterOk && leftWaterDepthCm > WATER_UNSAFE_DEPTH_CM;
  bool rightDeep = rightWaterOk && rightWaterDepthCm > WATER_UNSAFE_DEPTH_CM;
  bool leftWet = leftWaterOk && leftWaterDepthCm > WATER_SLOW_DEPTH_CM;
  bool rightWet = rightWaterOk && rightWaterDepthCm > WATER_SLOW_DEPTH_CM;

  if (leftDeep && rightDeep) {
    allowedSpeedPercent = SPEED_STOP;
    emergencyStopActive = true;
    return;
  }

  if (leftDeep && !rightDeep) {
    setSteeringForTurn(SERVO_SMALL_RIGHT_DEGREES, true);
    allowedSpeedPercent = min(allowedSpeedPercent, SPEED_10);
  } else if (rightDeep && !leftDeep) {
    setSteeringForTurn(SERVO_SMALL_LEFT_DEGREES, true);
    allowedSpeedPercent = min(allowedSpeedPercent, SPEED_10);
  } else if (leftWet || rightWet) {
    allowedSpeedPercent = min(allowedSpeedPercent, SPEED_30);
  }
}

// Rear lidar blocks reverse motion if reverse is added later.
void applyRearReverseProtection(int &allowedSpeedPercent) {
  if (allowedSpeedPercent < 0 && rearLidarOk && rearDistanceCm < REAR_DANGER_CM) {
    allowedSpeedPercent = SPEED_STOP;
    emergencyStopActive = true;
  }
}

// Avoid battery waste from constant creeping in stop-go traffic.
void applyStopGoLogic(int &allowedSpeedPercent) {
  if (latestCommand == "TRAFFIC" && frontLidarOk && frontDistanceCm < FRONT_VERY_CLOSE_CM) {
    allowedSpeedPercent = SPEED_STOP;
    stopGoWaitUntilMs = millis() + STOP_GO_RECHECK_MS;
  }
}

// Enforce failures, communication timeout, low battery, and emergency rules.
void applySafetyLimits(int &allowedSpeedPercent) {
  unsigned long commandAgeMs = millis() - lastCommandTimeMs;

  int failedLidarCount = 0;
  if (!frontLidarOk) failedLidarCount++;
  if (!rearLidarOk) failedLidarCount++;
  if (!leftLidarOk) failedLidarCount++;
  if (!rightLidarOk) failedLidarCount++;

  if (latestCommand == "EMERGENCY" || commandAgeMs > COMMAND_STOP_TIMEOUT_MS ||
      failedLidarCount >= 3 || criticalBatteryMode) {
    allowedSpeedPercent = SPEED_STOP;
    emergencyStopActive = true;
    return;
  }

  if (commandAgeMs > COMMAND_SLOW_TIMEOUT_MS) allowedSpeedPercent = min(allowedSpeedPercent, SPEED_10);
  if (lowBatteryMode) allowedSpeedPercent = min(allowedSpeedPercent, SPEED_30);
  if (millis() < stopGoWaitUntilMs) allowedSpeedPercent = SPEED_STOP;
  if (millis() < passingVehicleSlowUntilMs) allowedSpeedPercent = min(allowedSpeedPercent, SPEED_30);
}

// Decide the final local action.
void makeSafetyDecision() {
  emergencyStopActive = false;
  commandToSteering(latestCommand);

  int allowedSpeedPercent = commandToBaseSpeed(latestCommand);
  detectPassingVehicle();
  applyStopGoLogic(allowedSpeedPercent);
  applyObstacleAvoidance(allowedSpeedPercent);
  applyFloodLogic(allowedSpeedPercent);
  applyRearReverseProtection(allowedSpeedPercent);
  applySafetyLimits(allowedSpeedPercent);

  targetSpeedPercent = clampPercent(allowedSpeedPercent);
}

// Move current speed toward target speed smoothly.
void updateMotorSpeed() {
  unsigned long nowMs = millis();
  if (nowMs - lastMotorUpdateMs < MOTOR_UPDATE_INTERVAL_MS) return;
  lastMotorUpdateMs = nowMs;

  if (targetSpeedPercent == 0 && emergencyStopActive) {
    stopMotorsNow();
    return;
  }

  if (currentSpeedPercent < targetSpeedPercent) {
    currentSpeedPercent += ACCEL_STEP_PERCENT;
    if (currentSpeedPercent > targetSpeedPercent) currentSpeedPercent = targetSpeedPercent;
  } else if (currentSpeedPercent > targetSpeedPercent) {
    currentSpeedPercent -= BRAKE_STEP_PERCENT;
    if (currentSpeedPercent < targetSpeedPercent) currentSpeedPercent = targetSpeedPercent;
  }

  driveRobot(currentSpeedPercent, steeringTargetDegrees);
}

// Print simple telemetry for Python or the serial monitor.
void printStatus() {
  unsigned long nowMs = millis();
  if (nowMs - lastStatusPrintMs < STATUS_PRINT_INTERVAL_MS) return;
  lastStatusPrintMs = nowMs;

  Serial.print("STATUS,cmd="); Serial.print(latestCommand);
  Serial.print(",speed="); Serial.print(currentSpeedPercent);
  Serial.print(",target="); Serial.print(targetSpeedPercent);
  Serial.print(",front="); Serial.print(frontDistanceCm);
  Serial.print(",rear="); Serial.print(rearDistanceCm);
  Serial.print(",left="); Serial.print(leftDistanceCm);
  Serial.print(",right="); Serial.print(rightDistanceCm);
  Serial.print(",waterL="); Serial.print(leftWaterDepthCm, 1);
  Serial.print(",waterR="); Serial.print(rightWaterDepthCm, 1);
  Serial.print(",servo="); Serial.print(steeringTargetDegrees);
  Serial.print(",battery="); Serial.print(analogRead(BATTERY_PIN));
  Serial.print(",emergency="); Serial.println(emergencyStopActive ? "1" : "0");
}

// Bring up one VL53L0X with a unique I2C address.
bool startLidar(Adafruit_VL53L0X &sensor, int xshutPin, uint8_t newAddress) {
  digitalWrite(xshutPin, HIGH);
  delay(10);
  return sensor.begin(newAddress);
}

// Use XSHUT pins so every VL53L0X gets a unique address.
void setupLidarSensors() {
  pinMode(FRONT_XSHUT_PIN, OUTPUT);
  pinMode(REAR_XSHUT_PIN, OUTPUT);
  pinMode(LEFT_XSHUT_PIN, OUTPUT);
  pinMode(RIGHT_XSHUT_PIN, OUTPUT);

  digitalWrite(FRONT_XSHUT_PIN, LOW);
  digitalWrite(REAR_XSHUT_PIN, LOW);
  digitalWrite(LEFT_XSHUT_PIN, LOW);
  digitalWrite(RIGHT_XSHUT_PIN, LOW);
  delay(20);

  frontLidarOk = startLidar(frontLidar, FRONT_XSHUT_PIN, FRONT_LIDAR_ADDRESS);
  rearLidarOk = startLidar(rearLidar, REAR_XSHUT_PIN, REAR_LIDAR_ADDRESS);
  leftLidarOk = startLidar(leftLidar, LEFT_XSHUT_PIN, LEFT_LIDAR_ADDRESS);
  rightLidarOk = startLidar(rightLidar, RIGHT_XSHUT_PIN, RIGHT_LIDAR_ADDRESS);
}

// Prepare all output pins.
void setupPins() {
  pinMode(LEFT_MOTOR_FORWARD_PIN, OUTPUT);
  pinMode(LEFT_MOTOR_REVERSE_PIN, OUTPUT);
  pinMode(RIGHT_MOTOR_FORWARD_PIN, OUTPUT);
  pinMode(RIGHT_MOTOR_REVERSE_PIN, OUTPUT);
  pinMode(LEFT_WATER_TRIG_PIN, OUTPUT);
  pinMode(LEFT_WATER_ECHO_PIN, INPUT);
  pinMode(RIGHT_WATER_TRIG_PIN, OUTPUT);
  pinMode(RIGHT_WATER_ECHO_PIN, INPUT);
  stopMotorsNow();
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);
  Wire.begin();
  setupPins();
  steeringServo.attach(STEERING_SERVO_PIN);
  steeringServo.write(SERVO_CENTER_DEGREES);
  setupLidarSensors();
  latestCommand = "STOP";
  lastCommandTimeMs = millis();
  stopMotorsNow();
#if defined(__AVR__)
  wdt_enable(WDTO_2S);
#endif
  Serial.println("STATUS,startup=ready");
}

void loop() {
#if defined(__AVR__)
  wdt_reset();
#endif
  readSerialCommand();
  readSensors();
  makeSafetyDecision();
  updateSteeringReturn();
  updateMotorSpeed();
  printStatus();
}
