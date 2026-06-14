// =============================================================================
// COMPLETE MISSION NAVIGATOR
// =============================================================================

// --- Configuration & Pins ---
const int IR_THRESHOLD = 3100; 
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
float prev_error = 0.0;
const int MUX_CH[8] = {3, 1, 5, 6, 7, 8, 9, 10};
const float WEIGHTS[8] = {-3.5, -2.5, -1.5, -0.5, 0.5, 1.5, 2.5, 3.5};
int sensorActive[8] = {0};

// =============================================================================
// MOTOR & TURN FUNCTIONS
// =============================================================================

void setMotors(int leftPWM, int rightPWM) {
  if (leftPWM >= 0) { digitalWrite(AIN1, LOW); digitalWrite(AIN2, HIGH); }
  else { digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW); leftPWM = -leftPWM; }
  analogWrite(PWMA, constrain(leftPWM, 0, MAX_SPEED));

  if (rightPWM >= 0) { digitalWrite(BIN1, LOW); digitalWrite(BIN2, HIGH); }
  else { digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW); rightPWM = -rightPWM; }
  analogWrite(PWMB, constrain(rightPWM, 0, MAX_SPEED));
}

// Pivot left until the two centre sensors re-acquire the line
void doLeftTurn() {
  setMotors(-150, 150); delay(100);
  while (true) { readAllSensors(); if (sensorActive[3] || sensorActive[4]) break; }
}

// Pivot right until the two centre sensors re-acquire the line
void doRightTurn() {
  setMotors(150, -150); delay(180);
  while (true) { readAllSensors(); if (sensorActive[3] || sensorActive[4]) break; }
}

// Pivot left for a fixed duration (ms) — no sensor check
void turnLeftFor(int ms) {
  setMotors(-150, 150);
  delay(ms);
  stopMotors();
}

// Pivot right for a fixed duration (ms) — no sensor check
void turnRightFor(int ms) {
  setMotors(150, -150);
  delay(ms);
  stopMotors();
}

void stopMotors() { analogWrite(PWMA, 0); analogWrite(PWMB, 0); }

// =============================================================================
// SENSOR HELPERS
// =============================================================================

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

// Prints all 8 sensor raw ADC values and their active (1/0) state.
// Call once per loop iteration during debugging to monitor sensor readings.
// Example output:  [S0:2814/0] [S1:3521/1] [S2:3890/1] ...  active=3  pos=-0.50
void printSensorDebug() {
  readAllSensors();
  int activeCount = 0;
  float pos = computeWeightedPosition(activeCount);
  for (int i = 0; i < 8; i++) {
    selectMuxChannel(MUX_CH[i]); delayMicroseconds(50);
    int raw = analogRead(MUX_SIG);
    Serial.print("[S"); Serial.print(i); Serial.print(":");
    Serial.print(raw); Serial.print("/");
    Serial.print(sensorActive[i]); Serial.print("] ");
  }
  Serial.print(" active="); Serial.print(activeCount);
  Serial.print("  pos=");   Serial.println(pos);
}

float computeWeightedPosition(int &activeCount) {
  float sumWeight = 0.0; activeCount = 0;
  for (int i = 0; i < 8; i++) {
    if (sensorActive[i]) { sumWeight += WEIGHTS[i]; activeCount++; }
  }
  return (activeCount == 0) ? 0.0 : sumWeight / (float)activeCount;
}

// =============================================================================
// LINE FOLLOW FUNCTIONS
// =============================================================================

// Single PID step — keeps the robot centred on the line.
// Call this in a tight loop whenever you need continuous following.
void followLine() {
  readAllSensors();
  int activeCount = 0;
  float error = computeWeightedPosition(activeCount);
  if (activeCount < 7) {
    float pid_output = (Kp * error) + (Kd * (error - prev_error));
    prev_error = error;
    setMotors(BASE_SPEED + pid_output, BASE_SPEED - pid_output);
  }
}

void followLine_C() {
  readAllSensors();
  int activeCount = 0;
  float error = computeWeightedPosition(activeCount);

  // Check for the specific condition: 
  // Far left (index 0) is BLACK (1), Far right (index 7) is WHITE (0)
  if (sensorActive[0] == 1 && sensorActive[7] == 0) {
    // Ignore PID, force straight movement
    setMotors(BASE_SPEED, BASE_SPEED);
    prev_error = 0; // Reset error to prevent derivative jump
  } 
  else if (activeCount > 0 && activeCount < 7) {
    // Standard PID control
    float pid_output = (Kp * error) + (Kd * (error - prev_error));
    prev_error = error;
    setMotors(BASE_SPEED + pid_output, BASE_SPEED - pid_output);
  }
  else {
    // Optional: Handle loss of line or all sensors white/black
    setMotors(0, 0); 
  }
}

void followLineFor_C(int ms) {
  unsigned long start = millis();
  while (millis() - start < (unsigned long)ms) {
    followLine_C();
  }
  stopMotors();
}

// Follows the line using PID for a fixed duration (ms), then stops.
void followLineFor(int ms) {
  unsigned long start = millis();
  while (millis() - start < (unsigned long)ms) {
    followLine();
  }
  stopMotors();
}

// Follows the line and counts intersections.
// Stops (motors off) the moment the n-th intersection is reached.
//
// Accuracy improvements vs naive version:
//   1. CLEAR PHASE  — on entry, drives forward until 300 ms have passed
//      since the last junction reading. Prevents counting the junction
//      the robot is still sitting on after a turn.
//   2. POST-COUNT COAST — after each non-target junction, drives through
//      it for 200 ms before looking for the next one. Prevents the same
//      physical intersection being counted twice on the way out.
void driveToJunction(int n) {
  int count = 0;
  bool onJunction = false;

  // -- CLEAR PHASE --------------------------------------------------
  // Keep running PID. Every time we still see a junction (activeCount >= 6)
  // reset the timer. Only exit once we've been junction-free for 300 ms.
  {
    unsigned long offSince = millis();
    while (millis() - offSince < 250) {
      readAllSensors();
      int ac = 0;
      float err = computeWeightedPosition(ac);
      if (ac >= 6) offSince = millis();          // still on junction — reset
      if (ac < 7) {
        float pid = (Kp * err) + (Kd * (err - prev_error));
        prev_error = err;
        setMotors(BASE_SPEED + pid, BASE_SPEED - pid);
      }
    }
  }

  // -- COUNT PHASE --------------------------------------------------
  while (true) {
    readAllSensors();
    int activeCount = 0;
    float error = computeWeightedPosition(activeCount);

    if (activeCount >= 6) {
      if (!onJunction) {
        onJunction = true;
        count++;
        Serial.print("  junction "); Serial.print(count);
        Serial.print(" / "); Serial.println(n);

        if (count == n) { stopMotors(); return; } // target reached — stop here

        // POST-COUNT COAST: drive through this junction for 200 ms so the
        // robot fully exits before we start looking for the next one.
        unsigned long coastStart = millis();
        while (millis() - coastStart < 200) {
          readAllSensors();
          int ac2 = 0;
          float err2 = computeWeightedPosition(ac2);
          if (ac2 < 7) {
            float pid2 = (Kp * err2) + (Kd * (err2 - prev_error));
            prev_error = err2;
            setMotors(BASE_SPEED + pid2, BASE_SPEED - pid2);
          }
        }
        onJunction = false; // force-reset after coast so next jct is counted fresh
      }
    } else if (activeCount > 0) {
      onJunction = false; // robot has fully left the intersection
    }

    // PID — keep following while not fully on an intersection
    if (activeCount < 7) {
      float pid_output = (Kp * error) + (Kd * (error - prev_error));
      prev_error = error;
      setMotors(BASE_SPEED + pid_output, BASE_SPEED - pid_output);
    }
  }
}

// =============================================================================
// SETUP — MISSION SEQUENCE (reads like a step-by-step story)
// =============================================================================

void setup() {
  Serial.begin(115200);
  pinMode(MUX_S0, OUTPUT); pinMode(MUX_S1, OUTPUT);
  pinMode(MUX_S2, OUTPUT); pinMode(MUX_S3, OUTPUT);
  pinMode(AIN1, OUTPUT);   pinMode(AIN2, OUTPUT);   pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT);   pinMode(BIN2, OUTPUT);   pinMode(PWMB, OUTPUT);
  pinMode(STBY, OUTPUT);   digitalWrite(STBY, HIGH);
  analogReadResolution(12);


  // -------------------------------------------------------------------------
  // TURN 1 — follow line to the 4th junction, stop 1 s, turn RIGHT
  // -------------------------------------------------------------------------
  Serial.println("=== TURN 1: driving to junction 4 ===");
  driveToJunction(4);
  Serial.println("    stop 1s | LEFT");
  delay(500);
  doLeftTurn();

  // -------------------------------------------------------------------------
  // TURN 2 — follow line to the 3rd junction, stop 1 s, turn RIGHT
  //          (robot crosses checkpoint A on this leg)
  // -------------------------------------------------------------------------
  Serial.println("=== TURN 2: driving to junction 3 ===");
  driveToJunction(3);
  Serial.println("    stop 1s | LEFT | passing A");
  delay(500);
  doLeftTurn();

  // -------------------------------------------------------------------------
  // TURN 3 — follow line to the 1st junction, stop 2 s, turn LEFT
  //          (confirmation stop before heading toward checkpoint B)
  // -------------------------------------------------------------------------
  Serial.println("=== TURN 3: driving to junction 1 ===");
  driveToJunction(4);
  Serial.println("    stop 2s | RIGHT | toward B");
  delay(1000);
  doRightTurn();

  // -------------------------------------------------------------------------
  // TURN 4 — follow line to the 2nd junction, stop 1 s, turn LEFT
  //          (robot crosses checkpoint B on this leg)
  // -------------------------------------------------------------------------
  Serial.println("=== TURN 4: driving to junction 2 ===");
  BASE_SPEED = 90;
  driveToJunction(5);
  Serial.println("    stop 1s | RIGHT | passing B");
  stopMotors();
  BASE_SPEED = 100;
  delay(1000);
  doRightTurn();

  // reaching at checkpoint B. 
  stopMotors();
  delay(1000);
  driveToJunction(1);
  stopMotors();
  delay(1000);

  // // reaching one intersection. after B checkpoint
// Reach C junction after Checkpoint B
driveToJunction(2);
stopMotors();
delay(400);

// Small right alignment
turnRightFor(180);

stopMotors();
delay(1000);
// Move forward to capture line
setMotors(100, 100);
delay(50);
// turnRightFor(180);
// delay(100);

// driveToJunction(1);
// delay(100);
// turnLeftFor(100);
// setMotors(100, 100);

followLineFor(1000);
followLineFor_C(1750);
stopMotors();
delay(500);

setMotors(-200, 200);
delay(120);

setMotors(200,200);
delay(2000);
stopMotors();




// Stop here for testing

// while (true) { followLine(); }

}
// =============================================================================
// LOOP — intentionally empty; entire mission runs inside setup()
// =============================================================================

void loop() {}