#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ==========================================
// 1. MOTOR PINS (L298N) - Exactly as requested
// ==========================================
const int ENA = 32;
const int IN1 = 12;
const int IN2 = 14;
const int IN3 = 27;
const int IN4 = 26;
const int ENB = 25;

// ==========================================
// 2. BLE & SYSTEM STATE VARIABLES
// ==========================================
#define SERVICE_UUID           "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHARACTERISTIC_RX_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"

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

// Function Declarations
void setMotors(int leftSpeed, int rightSpeed);
void executeSearch();
void processTrackingData(String data);

// ==========================================
// 3. BLE CALLBACK HANDLER
// ==========================================
class MyCallbacks: public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pCharacteristic) {
        String data = pCharacteristic->getValue().c_str();
        
        if (data.length() > 0) {
            // Remove the '<' and '>' wrappers that Python sends
            if (data.startsWith("<") && data.endsWith(">")) {
                data = data.substring(1, data.length() - 1);
                processTrackingData(data); // Pass to your original logic
            }
        }
    }
};

class MyServerCallbacks: public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) {
        Serial.println("Python Dashboard Connected!");
    };
    void onDisconnect(BLEServer* pServer) {
        isAutoMode = false;
        setMotors(0, 0);
        currentState = "STANDBY";
        Serial.println("Python Dashboard Disconnected! Motors Stopped.");
        BLEDevice::startAdvertising();
    }
};

// ==========================================
// 4. MAIN SETUP & LOOP
// ==========================================
void setup() {
  Serial.begin(115200);
  Serial.println("Starting BLE System...");

  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  
  setMotors(0, 0); 

  // Initialize BLE
  BLEDevice::init("ESP32_Robot");
  BLEServer *pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());

  BLEService *pService = pServer->createService(SERVICE_UUID);
  BLECharacteristic *pRxCharacteristic = pService->createCharacteristic(
                                         CHARACTERISTIC_RX_UUID,
                                         BLECharacteristic::PROPERTY_WRITE |
                                         BLECharacteristic::PROPERTY_WRITE_NR
                                       );

  pRxCharacteristic->setCallbacks(new MyCallbacks());
  pService->start();

  BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  BLEDevice::startAdvertising();
  
  Serial.println("BLE Started! Waiting for <START> command...");
}

void loop() {
  // 1. CHECK FOR TIMEOUT (Only if we are in AUTO mode)
  if (isAutoMode && (millis() - lastTargetTime > SEARCH_TIMEOUT)) {
    executeSearch();
  }

  // 2. SEND TELEMETRY TO SERIAL MONITOR
  if (millis() - lastTelemetryTime > TELEMETRY_INTERVAL) {
    String telemetryString = "[" + currentState + "," + 
                             String(currentLeftSpeed) + "," + 
                             String(currentRightSpeed) + "]";
                             
    Serial.println(telemetryString); 
    lastTelemetryTime = millis();
  }
  
  delay(10); // Small delay to yield to the BLE background tasks
}

// ==========================================
// 5. YOUR EXACT MOVEMENT LOGIC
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

void processTrackingData(String data) {
  // --- HANDLE SYSTEM COMMANDS ---
  if (data == "START") {
    isAutoMode = true;
    lastTargetTime = millis(); 
    currentState = "IDLE";
    return;
  }
  
  if (data == "STOP") {
    isAutoMode = false;
    setMotors(0, 0);
    currentState = "STANDBY";
    return;
  }

  if (!isAutoMode) return;

  // --- PARSE CV TRACKING DATA ---
  int commaIndex = data.indexOf(',');
  if (commaIndex == -1) return; 
  
  int errX = data.substring(0, commaIndex).toInt();
  int errSize = data.substring(commaIndex + 1).toInt();

  if (errX == 999) return; 

  lastTargetTime = millis(); 

  // ==========================================
  // 1. DEADBAND (TOLERANCE ZONE)
  // ==========================================
  if (abs(errX) < 20) errX = 0;
  if (abs(errSize) < 20) errSize = 0;

  if (errX == 0 && errSize == 0) {
    currentState = "IDLE"; 
  } else {
    currentState = "TRACKING";
  }
  
  if (errX > 15) lastSeenDirection = 1;  
  if (errX < -15) lastSeenDirection = -1; 

  // ==========================================
  // 2. CALCULATE STEERING (TURNING)
  // ==========================================
  float P_steer = Kp_steer * errX;
  float D_steer = Kd_steer * (errX - prev_errX);
  int steeringCorrection = P_steer + D_steer;
  prev_errX = errX; 

  // ==========================================
  // 3. CALCULATE DISTANCE SPEED (WITH DECELERATION)
  // ==========================================
  int baseSpeed = 0;
  int absErrSize = abs(errSize);

  if (absErrSize > 0) {
    // Smoothly map the error to a speed. 
    // If error is 20 (close), speed is MIN_SPEED (80).
    // If error is 150+ (far), speed is 200.
    int mappedSpeed = map(absErrSize, 20, 150, MIN_SPEED, 200);
    
    // Safety clamp so it doesn't exceed 200
    mappedSpeed = constrain(mappedSpeed, MIN_SPEED, 200); 

    // Apply forward/backward direction
    if (errSize > 0) { 
      baseSpeed = -mappedSpeed; // Target too big -> Back up
    } else {
      baseSpeed = mappedSpeed;  // Target too small -> Move forward
    }
  }

  // --- MIX SPEEDS AND SEND TO MOTORS ---
  int leftSpeed = baseSpeed + steeringCorrection;
  int rightSpeed = baseSpeed - steeringCorrection;

  setMotors(leftSpeed, rightSpeed);
}
// ==========================================
// YOUR SMART MOTOR CONTROLLER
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