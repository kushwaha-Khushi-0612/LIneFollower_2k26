/*
Updated Code for LF-2 Robot
Includes correct pin mappings for Mega 2560 (from testing folders)
Sensor logic: 0 on Black, High on White
Button logic: D11 for Calibration, D12 to Start Line Following
*/

#ifndef cbi
#define cbi(sfr, bit) (_SFR_BYTE(sfr) &= ~_BV(bit))
#endif
#ifndef sbi
#define sbi(sfr, bit) (_SFR_BYTE(sfr) |= _BV(bit))
#endif

// ============================================================
// MOTOR PIN DEFINITIONS (TB6612FNG)
// ============================================================
#define AIN1 28
#define AIN2 29
#define PWMA 9

#define BIN1 31
#define BIN2 32
#define PWMB 10

#define STBY 30 // Standby pin


// ============================================================
// MULTIPLEXER PIN DEFINITIONS
// ============================================================
#define s0 4  
#define s1 5  
#define s2 6  
#define s3 7  
#define SIG A0 // Analog pin for multiplexer


// ============================================================
// BUTTONS & LED
// ============================================================
#define BUTTON_CALIBRATE 11
#define BUTTON_START 12
#define LED_PIN 13


// ============================================================
// LINE SETTINGS
// ============================================================
bool isBlackLine = 0;  // 1 for black line, 0 for white line
unsigned int numSensors = 16;


// ============================================================
// PID & CONTROL VARIABLES
// ============================================================
int P, D, I, previousError, PIDvalue;
double error;
int lsp, rsp;
int lfSpeed = 255;
int currentSpeed = 30;

// The middle top and bottom sensors are ignored for normal line following
int sensorWeight[16] = { 7, 6, 5, 4, 3, 2, 1, 0, 0, -1, -2, -3, -4, -5, -6, -7 };  

int activeSensors;
float Kp = 0.06;
float Kd = 1;
float Ki = 0;
int onLine = 1;
int minValues[16], maxValues[16], threshold[16], sensorValue[16], sensorArray[16];

double startMillis, prevMillis, elapsedTime;

// ============================================================
// SETUP
// ============================================================
void setup() {
  sbi(ADCSRA, ADPS2);
  cbi(ADCSRA, ADPS1);
  cbi(ADCSRA, ADPS0);

  Serial.begin(115200);

  // Motor Pins
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(PWMB, OUTPUT);
  
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);  // enable the motor driver

  // Multiplexer Pins
  pinMode(s0, OUTPUT);
  pinMode(s1, OUTPUT);
  pinMode(s2, OUTPUT);
  pinMode(s3, OUTPUT);
  pinMode(SIG, INPUT);

  // User Interface Pins
  pinMode(BUTTON_CALIBRATE, INPUT_PULLUP);
  pinMode(BUTTON_START, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  
  // Stop motors initially
  motor1run(0);
  motor2run(0);
}


// ============================================================
// MAIN LOOP
// ============================================================
void loop() {
  
  // 1. Wait for Button 11 to be pressed to trigger CALIBRATION
  while (digitalRead(BUTTON_CALIBRATE) == HIGH) {
    // Wait here until button on D11 is pushed (goes LOW)
  }
  delay(1000); // debounce delay
  calibrate(); // Run calibration routine

  // 2. Wait for Button 12 to be pressed to trigger LINE FOLLOWING
  while (digitalRead(BUTTON_START) == HIGH) {
    // Wait here until button on D12 is pushed (goes LOW)
  }
  delay(1000); // debounce delay

  // 3. Start Line Following Loop
  while (1) {
    startMillis = millis();
    
    // Read sensor data
    readLine();
    
    // Ramp up speed safely
    if (currentSpeed < lfSpeed) currentSpeed++;
    
    if (onLine == 1) {  // Line found -> PID LINE FOLLOW
      linefollow();
      digitalWrite(LED_PIN, HIGH);
    } else {            // Line lost -> SEARCH / SHARP TURN
      digitalWrite(LED_PIN, LOW);
      // Sharp axis spin based on last known direction
      if (previousError > 0) {
        motor1run(-200);
        motor2run(200);
      } else {
        motor1run(200);
        motor2run(-200);
      }
    }
    elapsedTime = millis() - startMillis;
  }
}

// ============================================================
// PID LINE FOLLOW LOGIC
// ============================================================
void linefollow() {
  error = 0;
  activeSensors = 0;

  for (int i = 0; i < 16; i++) {
    if (sensorArray[i]) {
      error += sensorWeight[i] * sensorArray[i] * sensorValue[i];
    }
    activeSensors += sensorArray[i];
  }
  
  if (activeSensors > 0) {
    error = error / activeSensors;
  }

  P = error;
  I = I + error;
  D = error - previousError;

  PIDvalue = (Kp * P) + (Ki * I) + (Kd * D);
  previousError = error;

  lsp = currentSpeed - PIDvalue;
  rsp = currentSpeed + PIDvalue;

  if (lsp > 255) lsp = 255;
  if (lsp < -255) lsp = -255;
  if (rsp > 255) rsp = 255;
  if (rsp < -255) rsp = -255;
  
  motor1run(lsp);
  motor2run(rsp);
}

// ============================================================
// CALIBRATION LOGIC
// ============================================================
void calibrate() {
  // Initialize min and max values
  for (int i = 0; i < 16; i++) {
    minValues[i] = sensorRead(i);
    maxValues[i] = sensorRead(i);
  }

  // Rotate and sample min/max readings for ~3 seconds
  for (int i = 0; i < 3000; i++) {
    motor1run(70);
    motor2run(-70);

    for (int j = 0; j < 16; j++) {
      int val = sensorRead(j);
      if (val < minValues[j]) {
        minValues[j] = val;
      }
      if (val > maxValues[j]) {
        maxValues[j] = val;
      }
    }
  }

  // Calculate threshold
  for (int i = 0; i < 16; i++) {
    threshold[i] = (minValues[i] + maxValues[i]) / 2;
    Serial.print(threshold[i]);
    Serial.print(" ");
  }
  Serial.println();

  // Stop motors when done
  motor1run(0);
  motor2run(0);
}

// ============================================================
// SENSOR READING AND MAPPING
// ============================================================
void readLine() {
  onLine = 0;
  for (int i = 0; i < 16; i++) {
    if (isBlackLine) {
      // Map LOW reading (black) to 1000, and HIGH reading (white) to 0
      sensorValue[i] = map(sensorRead(i), minValues[i], maxValues[i], 1000, 0);
    } else {
      // Map LOW reading (black) to 0, and HIGH reading (white) to 1000
      sensorValue[i] = map(sensorRead(i), minValues[i], maxValues[i], 0, 1000);
    }
    
    sensorValue[i] = constrain(sensorValue[i], 0, 1000);
    
    sensorArray[i] = sensorValue[i] > 500;

    if (sensorArray[i]) onLine = 1;
  }
}

// ============================================================
// MULTIPLEXER READ
// ============================================================
int sensorRead(int sensor) {
  digitalWrite(s0, sensor & 0x01);
  digitalWrite(s1, (sensor >> 1) & 0x01);
  digitalWrite(s2, (sensor >> 2) & 0x01);
  digitalWrite(s3, (sensor >> 3) & 0x01);
  
  // Let the MUX settle for a tiny moment
  delayMicroseconds(100); 
  
  return analogRead(SIG);
}

// ============================================================
// MOTOR 1 (LEFT) DRIVER
// ============================================================
void motor1run(int motorSpeed) {
  motorSpeed = constrain(motorSpeed, -255, 255);
  if (motorSpeed > 0) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    analogWrite(PWMA, motorSpeed);
  } else if (motorSpeed < 0) {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
    analogWrite(PWMA, abs(motorSpeed));
  } else {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
    analogWrite(PWMA, 0);
  }
}

// ============================================================
// MOTOR 2 (RIGHT) DRIVER
// ============================================================
void motor2run(int motorSpeed) {
  motorSpeed = constrain(motorSpeed, -255, 255);
  if (motorSpeed > 0) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
    analogWrite(PWMB, motorSpeed);
  } else if (motorSpeed < 0) {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
    analogWrite(PWMB, abs(motorSpeed));
  } else {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
    analogWrite(PWMB, 0);
  }
}
