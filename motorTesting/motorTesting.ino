// =====================================================
// Arduino Mega 2560 + TB6612FNG
// FINAL MOTOR TEST PROGRAM
// =====================================================

// ---------------- LEFT MOTOR ----------------

#define AIN1 28
#define AIN2 29
#define PWMA 9

// ---------------- RIGHT MOTOR ----------------

#define BIN1 31
#define BIN2 32
#define PWMB 10

// ---------------- TB6612 STANDBY ----------------

#define STBY 30

// ---------------- LEFT ENCODER ----------------

#define LEFT_C1 2
#define LEFT_C2 3

// ---------------- RIGHT ENCODER ----------------

#define RIGHT_C1 18
#define RIGHT_C2 19


// =====================================================
// MOTOR SPEED
// =====================================================

int motorSpeed = 255;


// =====================================================
// SETUP
// =====================================================

void setup() {

  // Motor pins
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);

  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);

  // Standby
  pinMode(STBY, OUTPUT);

  // Encoder pins
  pinMode(LEFT_C1, INPUT);
  pinMode(LEFT_C2, INPUT);

  pinMode(RIGHT_C1, INPUT);
  pinMode(RIGHT_C2, INPUT);

  // Enable driver
  digitalWrite(STBY, HIGH);

  // Stop
  stopMotors();

  Serial.begin(115200);

  Serial.println("=================================");
  Serial.println(" TB6612FNG MOTOR TEST");
  Serial.println(" Arduino Mega 2560");
  Serial.println("=================================");
  Serial.println();

  delay(2000);
}


// =====================================================
// MAIN TEST
// =====================================================

void loop() {

  // ---------------------------------------------------
  // LEFT FORWARD
  // ---------------------------------------------------

  Serial.println("LEFT MOTOR -> FORWARD");

  leftForward(motorSpeed);

  delay(2000);

  stopMotors();

  delay(1000);


  // ---------------------------------------------------
  // LEFT REVERSE
  // ---------------------------------------------------

  Serial.println("LEFT MOTOR -> REVERSE");

  leftReverse(motorSpeed);

  delay(2000);

  stopMotors();

  delay(1000);


  // ---------------------------------------------------
  // RIGHT FORWARD
  // ---------------------------------------------------

  Serial.println("RIGHT MOTOR -> FORWARD");

  rightForward(motorSpeed);

  delay(2000);

  stopMotors();

  delay(1000);


  // ---------------------------------------------------
  // RIGHT REVERSE
  // ---------------------------------------------------

  Serial.println("RIGHT MOTOR -> REVERSE");

  rightReverse(motorSpeed);

  delay(2000);

  stopMotors();

  delay(1000);


  // ---------------------------------------------------
  // BOTH FORWARD
  // ---------------------------------------------------

  Serial.println("BOTH MOTORS -> FORWARD");

  bothForward(motorSpeed);

  delay(2000);

  stopMotors();

  delay(1000);


  // ---------------------------------------------------
  // BOTH REVERSE
  // ---------------------------------------------------

  Serial.println("BOTH MOTORS -> REVERSE");

  bothReverse(motorSpeed);

  delay(2000);

  stopMotors();

  delay(2000);
}


// =====================================================
// LEFT MOTOR
// =====================================================

void leftForward(int speed) {

  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);

  analogWrite(PWMA, speed);
}


void leftReverse(int speed) {

  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, HIGH);

  analogWrite(PWMA, speed);
}


// =====================================================
// RIGHT MOTOR
// =====================================================

void rightForward(int speed) {

  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, LOW);

  analogWrite(PWMB, speed);
}


void rightReverse(int speed) {

  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, HIGH);

  analogWrite(PWMB, speed);
}


// =====================================================
// BOTH MOTORS
// =====================================================

void bothForward(int speed) {

  leftForward(speed);
  rightForward(speed);
}


void bothReverse(int speed) {

  leftReverse(speed);
  rightReverse(speed);
}


// =====================================================
// STOP MOTORS
// =====================================================

void stopMotors() {

  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);

  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);

  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, LOW);
}