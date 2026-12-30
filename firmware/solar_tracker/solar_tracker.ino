#define ENA 9
#define IN1 8
#define IN2 7

#define TOP_LDR A0
#define BOTTOM_LDR A1

// Reduced motor power
const int TOP_PWM = 160;       // Keep enough power for reliable UP movement
const int BOTTOM_PWM = 45;

// Hysteresis thresholds
const int START_THRESHOLD = 60;
const int STOP_THRESHOLD = 25;

// Reduced PID gains
float Kp = 0.20;
float Ki = 0.001;
float Kd = 0.01;

// Pulse duration limits
const unsigned long MIN_PULSE_MS = 50;
const unsigned long MAX_PULSE_MS = 80;

// Sampling interval
const unsigned long SAMPLE_TIME = 1000;
const float DT = 1.0;

// PID variables
float error = 0;
float previousError = 0;
float integral = 0;
float derivative = 0;
float pidOutput = 0;

const float INTEGRAL_LIMIT = 200.0;

bool tracking = false;
unsigned long lastSampleTime = 0;

void stopMotor() {
  analogWrite(ENA, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
}

void moveUp(unsigned long pulseTime) {
  Serial.println("ACTION: MOVE UP");

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, TOP_PWM);

  delay(pulseTime);
  stopMotor();
}

void moveDown(unsigned long pulseTime) {
  Serial.println("ACTION: MOVE DOWN");

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  analogWrite(ENA, BOTTOM_PWM);

  delay(pulseTime);
  stopMotor();
}

void resetPID() {
  integral = 0;
  previousError = 0;
  derivative = 0;
  pidOutput = 0;
}

void setup() {
  Serial.begin(115200);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(TOP_LDR, INPUT);
  pinMode(BOTTOM_LDR, INPUT);

  stopMotor();

  Serial.println("Solar Tracker: Gentle PID + Hysteresis");
  Serial.println("UP PWM = 160");
  Serial.println("DOWN PWM = 45");
  Serial.println("Start threshold = 60");
  Serial.println("Stop threshold = 25");
}

void loop() {
  unsigned long now = millis();

  if (now - lastSampleTime < SAMPLE_TIME) {
    return;
  }

  lastSampleTime = now;

  int topValue = analogRead(TOP_LDR);
  int bottomValue = analogRead(BOTTOM_LDR);

  // Signed error: target difference is zero
  error = (float)(topValue - bottomValue);
  float magnitude = abs(error);

  Serial.print("TOP: ");
  Serial.print(topValue);
  Serial.print(" | BOTTOM: ");
  Serial.print(bottomValue);
  Serial.print(" | ERROR: ");
  Serial.print(error);

  // Hysteresis
  if (!tracking && magnitude >= START_THRESHOLD) {
    tracking = true;
    resetPID();
    Serial.println(" | TRACKING STARTED");
  }

  if (tracking && magnitude <= STOP_THRESHOLD) {
    tracking = false;
    stopMotor();
    resetPID();
    Serial.println(" | TRACKING STOPPED");
    return;
  }

  if (!tracking) {
    stopMotor();
    Serial.println(" | MOTOR STOPPED");
    return;
  }

  // PID calculation
  integral += error * DT;
  integral = constrain(
    integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT
  );

  derivative = (error - previousError) / DT;

  pidOutput =
      (Kp * error)
    + (Ki * integral)
    + (Kd * derivative);

  previousError = error;

  // Keep the output consistent with the error direction
  if (error > 0 && pidOutput < 0) {
    pidOutput = 0;
  } else if (error < 0 && pidOutput > 0) {
    pidOutput = 0;
  }

  // Only move when PID output has a meaningful magnitude
  if (abs(pidOutput) < 15) {
    stopMotor();
    Serial.println(" | ACTION: STOP - small PID output");
    return;
  }

  // Map PID magnitude to a limited pulse duration
  float pulse = map(
    (long)constrain(abs(pidOutput), 15.0, 150.0),
    15, 150,
    MIN_PULSE_MS, MAX_PULSE_MS
  );

  unsigned long pulseTime = (unsigned long)pulse;

  Serial.print(" | PID: ");
  Serial.print(pidOutput);
  Serial.print(" | PULSE: ");
  Serial.print(pulseTime);
  Serial.println(" ms");

  if (error > 0) {
    // Bottom LDR is brighter
    moveDown(pulseTime);
  } else if (error < 0) {
    // Top LDR is brighter
    moveUp(pulseTime);
  } else {
    stopMotor();
  }
}