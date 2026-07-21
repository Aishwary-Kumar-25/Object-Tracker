#include "BluetoothSerial.h"

BluetoothSerial SerialBT;

// --- MOTOR PINS (L298N) ---
const int ENA = 32;
const int IN1 = 12;
const int IN2 = 14;
const int IN3 = 27;
const int IN4 = 26;
const int ENB = 25;

// --- BLUETOOTH VARIABLES ---
boolean isReceiving = false;
String receivedData = "";

// --- SYSTEM STATE ---
bool isAutoMode = false; // Starts in STANDBY until PC sends <START>

// --- TELEMETRY FOR DASHBOARD ---
unsigned long lastTelemetryTime = 0;
const int TELEMETRY_INTERVAL = 100; 
String currentState = "STANDBY";       
int currentLeftSpeed = 0;
int currentRightSpeed = 0;

// --- PID & TRACKING VARIABLES ---
float Kp_steer = 0.5;  
float Kd_steer = 0.1;  
float Kp_dist = 0.8;   

int prev_errX = 0;     
const int MAX_SPEED = 255;
const int MIN_SPEED = 80; 

// --- AUTO-SEARCH VARIABLES ---
unsigned long lastTargetTime = 0; 
int lastSeenDirection = 1;        
const int SEARCH_SPEED = 85;      // LOWERED to prevent camera motion blur!
const int SEARCH_TIMEOUT = 2000;  

void setup() {
  Serial.begin(115200);
  SerialBT.begin("Robot_Car_ESP32");
  Serial.println("Bluetooth Started! Waiting for <START> command...");

  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  
  setMotors(0, 0); 
}

void loop() {
  // 1. READ BLUETOOTH COMMANDS FROM PC
  while (SerialBT.available() > 0) {
    char c = SerialBT.read();
    
    if (c == '<') {
      isReceiving = true;
      receivedData = "";
    } else if (c == '>') {
      isReceiving = false;
      processTrackingData(receivedData); 
    } else if (isReceiving) {
      receivedData += c;
    }
  }

  // 2. CHECK FOR TIMEOUT (Only if we are in AUTO mode)
  if (isAutoMode && (millis() - lastTargetTime > SEARCH_TIMEOUT)) {
    executeSearch();
  }

  // 3. SEND TELEMETRY TO DASHBOARD
  if (millis() - lastTelemetryTime > TELEMETRY_INTERVAL) {
    String telemetryString = "[" + currentState + "," + 
                             String(currentLeftSpeed) + "," + 
                             String(currentRightSpeed) + "]";
                             
    SerialBT.println(telemetryString); 
    lastTelemetryTime = millis();
  }
}

// ==========================================
// AUTO SEARCH ROUTINE
// ==========================================
void executeSearch() {
  currentState = "SEARCHING";
  
  // Spin very slowly to prevent YOLO camera blur
  if (lastSeenDirection == 1) {
    setMotors(SEARCH_SPEED, -SEARCH_SPEED); // Spin Right
  } else {
    setMotors(-SEARCH_SPEED, SEARCH_SPEED); // Spin Left
  }
}

// ==========================================
// DATA PARSER & PID MOTOR CALCULATION
// ==========================================
void processTrackingData(String data) {
  // --- HANDLE SYSTEM COMMANDS ---
  if (data == "START") {
    isAutoMode = true;
    lastTargetTime = millis(); // Reset timer so it doesn't instantly search
    currentState = "IDLE";
    return;
  }
  
  if (data == "STOP") {
    isAutoMode = false;
    setMotors(0, 0);
    currentState = "STANDBY";
    return;
  }

  // If we are in STANDBY, ignore all tracking data
  if (!isAutoMode) return;

  // --- PARSE CV TRACKING DATA ---
  int commaIndex = data.indexOf(',');
  if (commaIndex == -1) return; // Invalid data format
  
  int errX = data.substring(0, commaIndex).toInt();
  int errSize = data.substring(commaIndex + 1).toInt();

  // CHECK IF TARGET IS LOST
  if (errX == 999) {
    return; // Don't process PID, wait for the timeout to trigger executeSearch()
  }

  // WE HAVE A TARGET! 
  lastTargetTime = millis(); 
  
  if (errX == 0 && errSize == 0) {
    currentState = "IDLE"; 
  } else {
    currentState = "TRACKING";
  }
  
  // Memory for search direction
  if (errX > 15) lastSeenDirection = 1;  
  if (errX < -15) lastSeenDirection = -1; 

  // --- CALCULATE SPEEDS ---
  float P_steer = Kp_steer * errX;
  float D_steer = Kd_steer * (errX - prev_errX);
  int steeringCorrection = P_steer + D_steer;
  prev_errX = errX; 

  int baseSpeed = -1 * (Kp_dist * errSize); 

  int leftSpeed = baseSpeed + steeringCorrection;
  int rightSpeed = baseSpeed - steeringCorrection;

  setMotors(leftSpeed, rightSpeed);
}

// ==========================================
// SMART MOTOR CONTROLLER
// ==========================================
void setMotors(int leftSpeed, int rightSpeed) {
  leftSpeed = constrain(leftSpeed, -MAX_SPEED, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, -MAX_SPEED, MAX_SPEED);

  currentLeftSpeed = leftSpeed;
  currentRightSpeed = rightSpeed;

  if (leftSpeed > 0) { digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW); }
  else if (leftSpeed < 0) { digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH); }
  else { digitalWrite(IN1, LOW); digitalWrite(IN2, LOW); }

  if (rightSpeed > 0) { digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW); }
  else if (rightSpeed < 0) { digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH); }
  else { digitalWrite(IN3, LOW); digitalWrite(IN4, LOW); }

  int absLeft = abs(leftSpeed);
  int absRight = abs(rightSpeed);
  
  if (absLeft > 0 && absLeft < MIN_SPEED) absLeft = MIN_SPEED;
  if (absRight > 0 && absRight < MIN_SPEED) absRight = MIN_SPEED;

  analogWrite(ENA, absLeft);
  analogWrite(ENB, absRight);
}