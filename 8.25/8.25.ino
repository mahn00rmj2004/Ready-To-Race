// =============================================================================
// COMPLETE MISSION NAVIGATOR
// =============================================================================

// --- Configuration & Pins ---
const int IR_THRESHOLD = 3200; 
float Kp = 33.0; float Kd = 11.0;
int BASE_SPEED = 100; int MAX_SPEED = 200;

#define MUX_S0 2
#define MUX_S1 3
#define MUX_S2 4
#define MUX_S3 5
#define MUX_SIG 26
#define PWMA 16
#define AIN1 14
#define AIN2 15
#define PWMB 10
#define BIN1 12
#define BIN2 11
#define STBY 13

// --- Variables ---
int junctionCount = 0;
int missionStep = 0; // 0: First Run, 1: Second Run, 2: Final Run
bool isDetecting = false;
float prev_error = 0.0;
const int MUX_CH[8] = {3, 1, 5, 6, 7, 8, 9, 10};
const float WEIGHTS[8] = {-3.5, -2.5, -1.5, -0.5, 0.5, 1.5, 2.5, 3.5};
int sensorActive[8] = {0};

// --- Motor & Turn Functions ---
void setMotors(int leftPWM, int rightPWM) {
  if (leftPWM >= 0) { digitalWrite(AIN1, LOW); digitalWrite(AIN2, HIGH); } 
  else { digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW); leftPWM = -leftPWM; }
  analogWrite(PWMA, constrain(leftPWM, 0, MAX_SPEED));

  if (rightPWM >= 0) { digitalWrite(BIN1, LOW); digitalWrite(BIN2, HIGH); } 
  else { digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW); rightPWM = -rightPWM; }
  analogWrite(PWMB, constrain(rightPWM, 0, MAX_SPEED));
}

void doLeftTurn() {
  setMotors(-190, 190); delay(180);
  while(true) { readAllSensors(); if (sensorActive[3] || sensorActive[4]) break; }
}

void doRightTurn() {
  setMotors(190, -190); delay(180);
  while(true) { readAllSensors(); if (sensorActive[3] || sensorActive[4]) break; }
}

void stopMotors() { analogWrite(PWMA, 0); analogWrite(PWMB, 0); }

// --- Sensor Helpers ---
void selectMuxChannel(int ch) {
  digitalWrite(MUX_S0, (ch >> 0) & 1); digitalWrite(MUX_S1, (ch >> 1) & 1);
  digitalWrite(MUX_S2, (ch >> 2) & 1); digitalWrite(MUX_S3, (ch >> 3) & 1);
}

void readAllSensors() {
  for (int i = 0; i < 8; i++) {
    selectMuxChannel(MUX_CH[i]); delayMicroseconds(50);
    sensorActive[i] = (analogRead(MUX_SIG) > IR_THRESHOLD) ? 1 : 0;
  }
}

float computeWeightedPosition(int &activeCount) {
  float sumWeight = 0.0; activeCount = 0;
  for (int i = 0; i < 8; i++) {
    if (sensorActive[i]) { sumWeight += WEIGHTS[i]; activeCount++; }
  }
  return (activeCount == 0) ? 0.0 : sumWeight / (float)activeCount;
}

void setup() {
  Serial.begin(115200);
  pinMode(MUX_S0, OUTPUT); pinMode(MUX_S1, OUTPUT); pinMode(MUX_S2, OUTPUT); pinMode(MUX_S3, OUTPUT);
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT); pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT); pinMode(PWMB, OUTPUT);
  pinMode(STBY, OUTPUT); digitalWrite(STBY, HIGH);
  analogReadResolution(12);
}

void loop() {
  readAllSensors();
  int activeCount = 0;
  float error = computeWeightedPosition(activeCount);

  // Intersection Detection
  if (activeCount >= 6) {
    if (!isDetecting) {
      isDetecting = true;
      junctionCount++;
      Serial.print("Junction: "); Serial.println(junctionCount);
      
      // --- MISSION LOGIC ---
      
      // Step 1: 4th Junction -> Left
      if (missionStep == 0 && junctionCount == 4) {
        doLeftTurn();
        junctionCount = 0;
        missionStep = 1;
      }
      // Step 2: 3rd Junction -> Left
      else if (missionStep == 1 && junctionCount == 3) {
        doLeftTurn();
        junctionCount = 0;
        missionStep = 2;
      }
      // Step 3: 4th Junction -> Right
      else if (missionStep == 2 && junctionCount == 4) {
        doRightTurn();
        junctionCount = 0;
        missionStep = 3;
      }
      // Step 4: 6th Junction -> Right
      else if (missionStep == 3 && junctionCount == 6) {
        doRightTurn();
        junctionCount = 0;
        missionStep = 4;
      }
      // Step 5: 2nd Junction -> Right
      else if (missionStep == 4 && junctionCount == 2) {
        doRightTurn();
        junctionCount = 0;
        missionStep = 5;
      }
      // Step 6: 2nd Junction -> Right (New)
      else if (missionStep == 5 && junctionCount == 2) {
        doRightTurn();
        junctionCount = 0;
        missionStep = 6;
      }
      // Stop condition
      else if (missionStep == 6) {
        stopMotors();
        Serial.println("MISSION COMPLETED");
        while(1);
      }
    }
  } else if (activeCount > 0) {
    isDetecting = false;
  }

  // PID Control
  if (activeCount < 7) {
    float pid_output = (Kp * error) + (Kd * (error - prev_error));
    prev_error = error;
    setMotors(BASE_SPEED + pid_output, BASE_SPEED - pid_output);
  }
}