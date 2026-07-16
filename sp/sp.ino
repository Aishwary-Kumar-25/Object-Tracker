// --- PIN DEFINITIONS ---
const int TRIG_PIN = 5;
const int ECHO_PIN = 18;

// --- SIGNAL PROCESSING VARIABLES ---
const int NUM_READINGS = 5;       // The "Window Size" for the Moving Average
int readings[NUM_READINGS];       // Array to store the acoustic readings
int readIndex = 0;                // Current position in the array
long total = 0;                   // Running total of all numbers in the array
int filteredDistance = 0;         // The final smoothed mathematical output

// --- SAFETY VARIABLES ---
const int CRITICAL_DISTANCE = 10; // Emergency brake threshold in cm

void setup() {
  Serial.begin(115200);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  // Fill the array with 0s to start clean
  for (int i = 0; i < NUM_READINGS; i++) {
    readings[i] = 0;
  }
}

void loop() {
  // 1. Get raw, noisy data from the sensor
  int rawDistance = getRawAcousticData();

  // 2. Apply the Digital Moving Average Filter
  // Subtract the oldest reading from the total
  total = total - readings[readIndex];
  
  // Add the newest reading into the array
  readings[readIndex] = rawDistance;
  
  // Add the newest reading to the total
  total = total + readings[readIndex];
  
  // Advance to the next position in the array (wrap around if at the end)
  readIndex = readIndex + 1;
  if (readIndex >= NUM_READINGS) {
    readIndex = 0;
  }

  // Calculate the smoothed average
  filteredDistance = total / NUM_READINGS;

  // 3. Hardware Override (Anti-Crash Logic)
  if (filteredDistance > 0 && filteredDistance <= CRITICAL_DISTANCE) {
    Serial.print("CRITICAL OVERRIDE: BRAKES APPLIED! | ");
    // Future integration: Code to cut power to L298N goes here
  } else {
    Serial.print("PATH CLEAR | ");
  }

  // 4. Print both lines so we can visualize the filter
  Serial.print("Raw: ");
  Serial.print(rawDistance);
  Serial.print(" , Filtered: ");
  Serial.println(filteredDistance);

  // Wait 50ms before firing the next sound wave
  delay(50); 
}

// --- HELPER FUNCTION: Fire the Sound Wave ---
int getRawAcousticData() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // Measure how long the sound took to bounce back
  long duration = pulseIn(ECHO_PIN, HIGH);
  
  // Calculate distance in cm (Speed of sound is 343m/s)
  int distanceCm = duration * 0.034 / 2;
  return distanceCm;
}