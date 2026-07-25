#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// --- MOTOR PINS (L298N) ---
const int ENA = 32;
const int IN1 = 12;
const int IN2 = 14;
const int IN3 = 27;
const int IN4 = 26;
const int ENB = 25;

#define SERVICE_UUID           "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHARACTERISTIC_RX_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"

bool isAutoMode = false; 

unsigned long lastTelemetryTime = 0;
const int TELEMETRY_INTERVAL = 100; 
String currentState = "STANDBY";       
int currentLeftSpeed = 0;
int currentRightSpeed = 0;

float Kp_steer = 0.5;  
float Kd_steer = 0.1;  
float Kp_dist = 0.8;   

int prev_errX = 0;     
const int MAX_SPEED = 255;
const int MIN_SPEED = 65; // Lowered so it can decelerate smoothly

void setMotors(int leftSpeed, int rightSpeed);
void processTrackingData(String data);

class MyCallbacks: public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pCharacteristic) {
        String data = pCharacteristic->getValue().c_str();
        if (data.length() > 0) {
            if (data.startsWith("<") && data.endsWith(">")) {
                data = data.substring(1, data.length() - 1);
                processTrackingData(data); 
            }
        }
    }
};

class MyServerCallbacks: public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) {
        Serial.println("Python Connected!");
    };
    void onDisconnect(BLEServer* pServer) {
        isAutoMode = false;
        setMotors(0, 0);
        currentState = "STANDBY";
        Serial.println("Python Disconnected! Motors Stopped.");
        BLEDevice::startAdvertising();
    }
};

void setup() {
  Serial.begin(115200);
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  
  setMotors(0, 0); 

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
}

void loop() {
  // Send Telemetry to Serial Monitor
  if (millis() - lastTelemetryTime > TELEMETRY_INTERVAL) {
    String telemetryString = "[" + currentState + "," + 
                             String(currentLeftSpeed) + "," + 
                             String(currentRightSpeed) + "]";
    Serial.println(telemetryString); 
    lastTelemetryTime = millis();
  }
  delay(10); 
}

void processTrackingData(String data) {
  if (data == "START") {
    isAutoMode = true;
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

  int commaIndex = data.indexOf(',');
  if (commaIndex == -1) return; 
  
  int errX = data.substring(0, commaIndex).toInt();
  int errSize = data.substring(commaIndex + 1).toInt();

  // ==========================================
  // PURE STOP LOGIC
  // ==========================================
  if (errX == 999) {
    setMotors(0, 0); // Immediately cut power to the motors
    currentState = "LOST";
    return; 
  }

  // DEADBAND (TOLERANCE ZONE)
  if (abs(errX) < 40) errX = 0;
  if (abs(errSize) < 40) errSize = 0;

  if (errX == 0 && errSize == 0) {
    currentState = "IDLE";
    setMotors(0,0);
    prev_errX = 0; 
    return;
  } else {
    currentState = "TRACKING";
  }

  // STEERING
  float P_steer = Kp_steer * errX;
  float D_steer = Kd_steer * (errX - prev_errX);
  int steeringCorrection = P_steer + D_steer;
  prev_errX = errX; 

  // DISTANCE & REVERSE FIX
  int baseSpeed = 0;
  int absErrSize = abs(errSize);

  if (absErrSize > 0) {
    int mappedSpeed = map(absErrSize, 20, 150, MIN_SPEED, 130);
    mappedSpeed = constrain(mappedSpeed, MIN_SPEED, 130); 

    // Reversed: Positive is forward, Negative is backward
    if (errSize > 0) { 
      baseSpeed = mappedSpeed;  
    } else {
      baseSpeed = -mappedSpeed; 
    }
  }

  // SEND TO MOTORS
  int leftSpeed = baseSpeed + steeringCorrection;
  int rightSpeed = baseSpeed - steeringCorrection;
  setMotors(leftSpeed, rightSpeed);
}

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