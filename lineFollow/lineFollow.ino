// ============================================================
// FINAL LINE FOLLOWER
// Arduino Mega 2560
// TB6612FNG + 16 Channel IR + CD74HC4067
//
// BLACK LINE ON WHITE BACKGROUND
//
// BLACK = 1
// WHITE = 0
//
// STARTUP:
// 1. Sensor calibration
// 2. Robot rotates in place
// 3. Individual MIN/MAX for all 16 sensors
// 4. Individual threshold calculated
// 5. Line following starts
// 6. Dynamic Kp + Kd + Ki
// ============================================================


// ============================================================
// MOTOR DRIVER
// ============================================================

#define AIN1 28
#define AIN2 29
#define PWMA 9

#define BIN1 31
#define BIN2 32
#define PWMB 10

#define STBY 30


// ============================================================
// MULTIPLEXER
// ============================================================

#define MUX_S0 4
#define MUX_S1 5
#define MUX_S2 6
#define MUX_S3 7

#define MUX_SIG A0

#define NUM_SENSORS 16


// ============================================================
// SENSOR WEIGHTS
// ============================================================

const int sensorWeight[NUM_SENSORS] = {
  -7500,
  -6500,
  -5500,
  -4500,
  -3500,
  -2500,
  -1500,
  -500,

   500,
   1500,
   2500,
   3500,
   4500,
   5500,
   6500,
   7500
};


// ============================================================
// SENSOR CALIBRATION ARRAYS
// ============================================================

int sensorMin[NUM_SENSORS];
int sensorMax[NUM_SENSORS];
int sensorThreshold[NUM_SENSORS];


// ============================================================
// CALIBRATION SETTINGS
// ============================================================

#define CALIBRATION_TIME 5000
#define CALIBRATION_SPEED 100


// ============================================================
// MOTOR SPEED
// ============================================================

int BASE_SPEED = 160;

#define MAX_PWM 255


// ============================================================
// DYNAMIC PID LIMITS
// ============================================================

// Kp becomes higher when error becomes higher
float KP_MIN = 0.050;
float KP_MAX = 0.180;


// Kd becomes higher during larger corrections
float KD_MIN = 0.15;
float KD_MAX = 0.80;


// Ki is kept small
float KI_MIN = 0.00000;
float KI_MAX = 0.00005;


// ============================================================
// PID VARIABLES
// ============================================================

float Kp;
float Kd;
float Ki;

float lineError = 0;
float previousError = 0;

float integral = 0;

unsigned long previousTime;


// ============================================================
// SETUP
// ============================================================

void setup() {

  Serial.begin(115200);


  // ----------------------------------------------------------
  // MOTOR PINS
  // ----------------------------------------------------------

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);

  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);

  pinMode(STBY, OUTPUT);


  // ----------------------------------------------------------
  // MULTIPLEXER PINS
  // ----------------------------------------------------------

  pinMode(MUX_S0, OUTPUT);
  pinMode(MUX_S1, OUTPUT);
  pinMode(MUX_S2, OUTPUT);
  pinMode(MUX_S3, OUTPUT);


  // ----------------------------------------------------------
  // ENABLE TB6612
  // ----------------------------------------------------------

  digitalWrite(STBY, HIGH);


  // ----------------------------------------------------------
  // STOP
  // ----------------------------------------------------------

  stopMotors();


  Serial.println();
  Serial.println("======================================");
  Serial.println("   16 SENSOR LINE FOLLOWER");
  Serial.println("   ARDUINO MEGA 2560");
  Serial.println("======================================");
  Serial.println();


  delay(1000);


  // ----------------------------------------------------------
  // CALIBRATE
  // ----------------------------------------------------------

  calibrateSensors();


  // ----------------------------------------------------------
  // RESET PID
  // ----------------------------------------------------------

  lineError = 0;
  previousError = 0;
  integral = 0;

  previousTime = micros();


  Serial.println();
  Serial.println("======================================");
  Serial.println("       LINE FOLLOWING STARTED");
  Serial.println("======================================");
  Serial.println();

  delay(500);
}


// ============================================================
// MAIN LOOP
// ============================================================

void loop() {

  bool lineDetected = calculateLineError();


  // ----------------------------------------------------------
  // LINE LOST
  // ----------------------------------------------------------

  if (!lineDetected) {

    // Search in direction of previous line position

    if (previousError < 0) {

      // Search LEFT

      setMotorSpeed(
        -80,
        130
      );

    }
    else {

      // Search RIGHT

      setMotorSpeed(
        130,
        -80
      );
    }

    return;
  }


  // ----------------------------------------------------------
  // PID
  // ----------------------------------------------------------

  dynamicPID();
}


// ============================================================
// SENSOR CALIBRATION
// ============================================================

void calibrateSensors() {

  Serial.println("======================================");
  Serial.println("      SENSOR CALIBRATION");
  Serial.println("======================================");
  Serial.println();

  Serial.println("Robot will rotate.");
  Serial.println("Make sure sensors pass over");
  Serial.println("both BLACK and WHITE surfaces.");
  Serial.println();


  // ----------------------------------------------------------
  // INITIALIZE MIN/MAX
  // ----------------------------------------------------------

  for (int i = 0; i < NUM_SENSORS; i++) {

    sensorMin[i] = 1023;
    sensorMax[i] = 0;
  }


  // ----------------------------------------------------------
  // START ROTATION
  //
  // Based on your confirmed motor polarity:
  //
  // LEFT  FORWARD
  // RIGHT REVERSE
  //
  // This produces an in-place rotation.
  // ----------------------------------------------------------

  setMotorSpeed(
    CALIBRATION_SPEED,
    -CALIBRATION_SPEED
  );


  unsigned long startTime = millis();


  // ----------------------------------------------------------
  // CALIBRATION
  // ----------------------------------------------------------

  while (
    millis() - startTime <
    CALIBRATION_TIME
  ) {

    for (
      int i = 0;
      i < NUM_SENSORS;
      i++
    ) {

      int raw = readSensor(i);


      // Update minimum

      if (raw < sensorMin[i]) {

        sensorMin[i] = raw;
      }


      // Update maximum

      if (raw > sensorMax[i]) {

        sensorMax[i] = raw;
      }
    }
  }


  // ----------------------------------------------------------
  // STOP
  // ----------------------------------------------------------

  stopMotors();

  delay(500);


  // ----------------------------------------------------------
  // CALCULATE INDIVIDUAL THRESHOLDS
  // ----------------------------------------------------------

  Serial.println();
  Serial.println("CALIBRATION RESULTS");
  Serial.println("--------------------");


  for (
    int i = 0;
    i < NUM_SENSORS;
    i++
  ) {

    sensorThreshold[i] =
      (sensorMin[i] + sensorMax[i]) / 2;


    Serial.print("S");
    Serial.print(i);

    Serial.print("  MIN=");
    Serial.print(sensorMin[i]);

    Serial.print("  MAX=");
    Serial.print(sensorMax[i]);

    Serial.print("  THR=");
    Serial.println(sensorThreshold[i]);
  }


  Serial.println();
  Serial.println("CALIBRATION COMPLETE");
  Serial.println();

  delay(1000);
}


// ============================================================
// READ ONE MUX CHANNEL
// ============================================================

int readSensor(int channel) {

  digitalWrite(
    MUX_S0,
    (channel & 0x01)
      ? HIGH
      : LOW
  );

  digitalWrite(
    MUX_S1,
    (channel & 0x02)
      ? HIGH
      : LOW
  );

  digitalWrite(
    MUX_S2,
    (channel & 0x04)
      ? HIGH
      : LOW
  );

  digitalWrite(
    MUX_S3,
    (channel & 0x08)
      ? HIGH
      : LOW
  );


  // MUX settling time

  delayMicroseconds(5);


  return analogRead(MUX_SIG);
}


// ============================================================
// CALCULATE LINE POSITION
// ============================================================
//
// BLACK = 1
// WHITE = 0
//
// For your current sensor polarity:
//
// RAW < THRESHOLD  -> BLACK -> 1
// RAW >= THRESHOLD -> WHITE -> 0
//
// ============================================================

bool calculateLineError() {

  long weightedSum = 0;

  long totalValue = 0;

  int activeSensors = 0;


  for (
    int i = 0;
    i < NUM_SENSORS;
    i++
  ) {

    int raw = readSensor(i);


    // --------------------------------------------------------
    // BLACK LINE = 1
    // WHITE = 0
    // --------------------------------------------------------

    int binaryValue;


    if (
      raw < sensorThreshold[i]
    ) {

      binaryValue = 1;
    }
    else {

      binaryValue = 0;
    }


    // --------------------------------------------------------
    // POSITION CALCULATION
    // --------------------------------------------------------

    if (binaryValue == 1) {

      weightedSum +=
        sensorWeight[i];

      totalValue += 1;

      activeSensors++;
    }
  }


  // ----------------------------------------------------------
  // NO LINE
  // ----------------------------------------------------------

  if (activeSensors == 0) {

    return false;
  }


  // ----------------------------------------------------------
  // LINE POSITION
  // ----------------------------------------------------------

  lineError =
    (float)weightedSum /
    (float)totalValue;


  return true;
}


// ============================================================
// DYNAMIC PID
// ============================================================

void dynamicPID() {

  unsigned long currentTime =
    micros();


  float dt =
    (currentTime - previousTime)
    / 1000000.0;


  previousTime = currentTime;


  if (dt < 0.001) {

    dt = 0.001;
  }


  // ==========================================================
  // ERROR MAGNITUDE
  // ==========================================================

  float errorMagnitude =
    abs(lineError);


  // ==========================================================
  // ERROR RATIO
  // ==========================================================

  float errorRatio =
    errorMagnitude / 7500.0;


  errorRatio =
    constrain(
      errorRatio,
      0.0,
      1.0
    );


  // ==========================================================
  // DYNAMIC KP
  // ==========================================================

  Kp =
    KP_MIN +
    (
      KP_MAX - KP_MIN
    ) * errorRatio;


  // ==========================================================
  // DYNAMIC KD
  // ==========================================================

  Kd =
    KD_MIN +
    (
      KD_MAX - KD_MIN
    ) * errorRatio;


  // ==========================================================
  // DYNAMIC KI
  // ==========================================================

  Ki =
    KI_MAX -
    (
      KI_MAX - KI_MIN
    ) * errorRatio;


  // ==========================================================
  // INTEGRAL
  // ==========================================================

  integral +=
    lineError * dt;


  integral =
    constrain(
      integral,
      -3000,
      3000
    );


  // ==========================================================
  // DERIVATIVE
  // ==========================================================

  float derivative =
    (
      lineError -
      previousError
    ) / dt;


  // ==========================================================
  // PID COMPONENTS
  // ==========================================================

  float P =
    Kp * lineError;


  float I =
    Ki * integral;


  float D =
    Kd * derivative;


  // ==========================================================
  // FINAL CORRECTION
  // ==========================================================

  float correction =
    P + I + D;


  // ==========================================================
  // MOTOR SPEED
  // ==========================================================

  int leftSpeed =
    BASE_SPEED + correction;


  int rightSpeed =
    BASE_SPEED - correction;


  leftSpeed =
    constrain(
      leftSpeed,
      -MAX_PWM,
      MAX_PWM
    );


  rightSpeed =
    constrain(
      rightSpeed,
      -MAX_PWM,
      MAX_PWM
    );


  // ==========================================================
  // DRIVE
  // ==========================================================

  setMotorSpeed(
    leftSpeed,
    rightSpeed
  );


  previousError =
    lineError;
}


// ============================================================
// MOTOR CONTROL
// ============================================================
//
// YOUR CONFIRMED MOTOR POLARITY:
//
// LEFT FORWARD:
// AIN1 HIGH
// AIN2 LOW
//
// RIGHT FORWARD:
// BIN1 HIGH
// BIN2 LOW
//
// ============================================================

void setMotorSpeed(
  int leftSpeed,
  int rightSpeed
) {

  leftSpeed =
    constrain(
      leftSpeed,
      -255,
      255
    );

  rightSpeed =
    constrain(
      rightSpeed,
      -255,
      255
    );


  // ==========================================================
  // LEFT MOTOR
  // ==========================================================

  if (leftSpeed > 0) {

    // FORWARD

    digitalWrite(
      AIN1,
      HIGH
    );

    digitalWrite(
      AIN2,
      LOW
    );

    analogWrite(
      PWMA,
      leftSpeed
    );
  }

  else if (leftSpeed < 0) {

    // REVERSE

    digitalWrite(
      AIN1,
      LOW
    );

    digitalWrite(
      AIN2,
      HIGH
    );

    analogWrite(
      PWMA,
      -leftSpeed
    );
  }

  else {

    // STOP

    digitalWrite(
      AIN1,
      LOW
    );

    digitalWrite(
      AIN2,
      LOW
    );

    analogWrite(
      PWMA,
      0
    );
  }


  // ==========================================================
  // RIGHT MOTOR
  // ==========================================================

  if (rightSpeed > 0) {

    // FORWARD

    digitalWrite(
      BIN1,
      HIGH
    );

    digitalWrite(
      BIN2,
      LOW
    );

    analogWrite(
      PWMB,
      rightSpeed
    );
  }

  else if (rightSpeed < 0) {

    // REVERSE

    digitalWrite(
      BIN1,
      LOW
    );

    digitalWrite(
      BIN2,
      HIGH
    );

    analogWrite(
      PWMB,
      -rightSpeed
    );
  }

  else {

    // STOP

    digitalWrite(
      BIN1,
      LOW
    );

    digitalWrite(
      BIN2,
      LOW
    );

    analogWrite(
      PWMB,
      0
    );
  }
}


// ============================================================
// STOP MOTORS
// ============================================================

void stopMotors() {

  analogWrite(
    PWMA,
    0
  );

  analogWrite(
    PWMB,
    0
  );


  digitalWrite(
    AIN1,
    LOW
  );

  digitalWrite(
    AIN2,
    LOW
  );


  digitalWrite(
    BIN1,
    LOW
  );

  digitalWrite(
    BIN2,
    LOW
  );
}