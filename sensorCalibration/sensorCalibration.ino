// ============================================================
// 16-CHANNEL IR SENSOR + TB6612FNG
// ARDUINO MEGA 2560
//
// OUTPUT: ONLY 16 SENSOR BITS
//
// Current mode:
// BLACK LINE ON WHITE BACKGROUND
// ============================================================


// ============================================================
// MULTIPLEXER
// ============================================================

#define S0 4
#define S1 5
#define S2 6
#define S3 7

#define SIG A0

#define NUM_SENSORS 16


// ============================================================
// TB6612FNG
// ============================================================

// LEFT MOTOR
#define AIN1 28
#define AIN2 29
#define PWMA 9

// RIGHT MOTOR
#define BIN1 31
#define BIN2 32
#define PWMB 10

// STANDBY
#define STBY 30


// ============================================================
// LINE MODE
// ============================================================

// 0 = BLACK LINE ON WHITE
// 1 = WHITE LINE ON BLACK

#define BLACK_LINE_ON_WHITE 0
#define WHITE_LINE_ON_BLACK 1

int LINE_MODE = BLACK_LINE_ON_WHITE;


// ============================================================
// CALIBRATION SETTINGS
// ============================================================

int calibrationSpeed = 150;

unsigned long calibrationTime = 5000;


// ============================================================
// SENSOR ARRAYS
// ============================================================

int sensorRaw[NUM_SENSORS];

int sensorMin[NUM_SENSORS];

int sensorMax[NUM_SENSORS];

int sensorThreshold[NUM_SENSORS];

int sensorDigital[NUM_SENSORS];


// ============================================================
// SETUP
// ============================================================

void setup() {

  Serial.begin(115200);


  // ---------------- MULTIPLEXER ----------------

  pinMode(S0, OUTPUT);
  pinMode(S1, OUTPUT);
  pinMode(S2, OUTPUT);
  pinMode(S3, OUTPUT);

  pinMode(SIG, INPUT);


  // ---------------- MOTOR DRIVER ----------------

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);

  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);

  pinMode(STBY, OUTPUT);


  // Enable TB6612FNG
  digitalWrite(STBY, HIGH);


  // Stop motors
  stopMotors();


  // ---------------- INITIALIZE SENSORS ----------------

  for (int i = 0; i < NUM_SENSORS; i++) {

    sensorMin[i] = 1023;

    sensorMax[i] = 0;

    sensorThreshold[i] = 0;

    sensorRaw[i] = 0;

    sensorDigital[i] = 0;
  }


  // ========================================================
  // CALIBRATION DELAY
  // ========================================================

  delay(1000);

  delay(1000);

  delay(1000);


  // ========================================================
  // START CALIBRATION
  // ========================================================

  unsigned long startTime = millis();

  rotateCalibration();


  while (millis() - startTime < calibrationTime) {

    readAllSensors();

    updateMinMax();
  }


  // Stop after calibration
  stopMotors();


  // ========================================================
  // CALCULATE INDIVIDUAL THRESHOLDS
  // ========================================================

  for (int i = 0; i < NUM_SENSORS; i++) {

    sensorThreshold[i] =
      (sensorMin[i] + sensorMax[i]) / 2;
  }


  delay(500);
}


// ============================================================
// MAIN LOOP
// ============================================================

void loop() {

  // Read all 16 sensors
  readAllSensors();


  // Convert to 0 / 1
  convertSensors();


  // Print ONLY 16 bits
  printBinarySensors();


  delay(50);
}


// ============================================================
// READ ALL SENSORS
// ============================================================

void readAllSensors() {

  for (int i = 0; i < NUM_SENSORS; i++) {

    setMuxChannel(i);

    delayMicroseconds(100);

    sensorRaw[i] = analogRead(SIG);
  }
}


// ============================================================
// UPDATE MIN/MAX
// ============================================================

void updateMinMax() {

  for (int i = 0; i < NUM_SENSORS; i++) {

    if (sensorRaw[i] < sensorMin[i]) {

      sensorMin[i] = sensorRaw[i];
    }


    if (sensorRaw[i] > sensorMax[i]) {

      sensorMax[i] = sensorRaw[i];
    }
  }
}


// ============================================================
// CONVERT SENSOR VALUES TO 0 / 1
// ============================================================

void convertSensors() {

  for (int i = 0; i < NUM_SENSORS; i++) {


    // ======================================================
    // BLACK LINE ON WHITE BACKGROUND
    // ======================================================

    if (LINE_MODE == BLACK_LINE_ON_WHITE) {

      if (sensorRaw[i] < sensorThreshold[i]) {

        sensorDigital[i] = 1;

      } else {

        sensorDigital[i] = 0;
      }
    }


    // ======================================================
    // WHITE LINE ON BLACK BACKGROUND
    // ======================================================

    else {

      if (sensorRaw[i] > sensorThreshold[i]) {

        sensorDigital[i] = 1;

      } else {

        sensorDigital[i] = 0;
      }
    }
  }
}


// ============================================================
// PRINT ONLY 16 BITS
// ============================================================

void printBinarySensors() {

  for (int i = 0; i < NUM_SENSORS; i++) {

    Serial.print(sensorDigital[i]);
  }

  Serial.println();
}


// ============================================================
// MULTIPLEXER CHANNEL SELECT
// ============================================================

void setMuxChannel(byte channel) {

  digitalWrite(S0, channel & 0x01);

  digitalWrite(S1, (channel >> 1) & 0x01);

  digitalWrite(S2, (channel >> 2) & 0x01);

  digitalWrite(S3, (channel >> 3) & 0x01);
}


// ============================================================
// CALIBRATION ROTATION
// ============================================================

void rotateCalibration() {

  // LEFT MOTOR FORWARD

  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);

  analogWrite(PWMA, calibrationSpeed);


  // RIGHT MOTOR REVERSE

  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, HIGH);

  analogWrite(PWMB, calibrationSpeed);
}


// ============================================================
// STOP MOTORS
// ============================================================

void stopMotors() {

  analogWrite(PWMA, 0);

  analogWrite(PWMB, 0);


  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);

  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, LOW);
}