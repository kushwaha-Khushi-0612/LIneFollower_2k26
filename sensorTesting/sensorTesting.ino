// ============================================================
// 16-CHANNEL IR SENSOR TEST
// Arduino Mega 2560 + 16 Channel Multiplexer
// ============================================================

// ---------------- MULTIPLEXER PINS ----------------
#define S0 4
#define S1 5
#define S2 6
#define S3 7

// ---------------- SENSOR SIGNAL ----------------
#define SIG A0


// ============================================================
// LINE COLOR CONFIGURATION
// ============================================================

// Current setup:
// BLACK LINE ON WHITE BACKGROUND
//
// Change to:
// WHITE_LINE_ON_BLACK
//
// whenever you want to reverse the interpretation.

#define BLACK_LINE_ON_WHITE 0
#define WHITE_LINE_ON_BLACK 1

int LINE_MODE = BLACK_LINE_ON_WHITE;


// ============================================================
// SENSOR SETTINGS
// ============================================================

// Number of sensors
#define NUM_SENSORS 16

// Analog threshold
// Adjust this after checking Serial Monitor
int threshold = 500;


// ============================================================
// SENSOR VALUES
// ============================================================

int sensorRaw[NUM_SENSORS];
int sensorDigital[NUM_SENSORS];


// ============================================================
// SETUP
// ============================================================

void setup() {

  Serial.begin(115200);

  // Multiplexer select pins
  pinMode(S0, OUTPUT);
  pinMode(S1, OUTPUT);
  pinMode(S2, OUTPUT);
  pinMode(S3, OUTPUT);

  // SIG is analog input
  pinMode(SIG, INPUT);

  // Start multiplexer at channel 0
  setMuxChannel(0);

  Serial.println();
  Serial.println("==========================================");
  Serial.println("  16 CHANNEL IR SENSOR TEST");
  Serial.println("  Arduino Mega 2560");
  Serial.println("==========================================");

  Serial.print("Line Mode: ");

  if (LINE_MODE == BLACK_LINE_ON_WHITE) {
    Serial.println("BLACK LINE ON WHITE");
  }
  else {
    Serial.println("WHITE LINE ON BLACK");
  }

  Serial.println();

  Serial.println("CH0 CH1 CH2 CH3 CH4 CH5 CH6 CH7");
  Serial.println("CH8 CH9 CH10 CH11 CH12 CH13 CH14 CH15");
  Serial.println("------------------------------------------");

  delay(1000);
}


// ============================================================
// MAIN LOOP
// ============================================================

void loop() {

  // Read all 16 sensors
  for (int i = 0; i < NUM_SENSORS; i++) {

    // Select multiplexer channel
    setMuxChannel(i);

    // Small settling time
    delayMicroseconds(100);

    // Read analog value
    sensorRaw[i] = analogRead(SIG);

    // Convert to digital based on line mode
    if (LINE_MODE == BLACK_LINE_ON_WHITE) {

      // Black = detected
      if (sensorRaw[i] < threshold) {
        sensorDigital[i] = 1;
      }
      else {
        sensorDigital[i] = 0;
      }
    }

    else {

      // White = detected
      if (sensorRaw[i] > threshold) {
        sensorDigital[i] = 1;
      }
      else {
        sensorDigital[i] = 0;
      }
    }
  }


  // ========================================================
  // PRINT RAW VALUES
  // ========================================================

  Serial.println();

  Serial.print("RAW: ");

  for (int i = 0; i < NUM_SENSORS; i++) {

    Serial.print(sensorRaw[i]);

    if (i < NUM_SENSORS - 1) {
      Serial.print(" | ");
    }
  }


  // ========================================================
  // PRINT DIGITAL VALUES
  // ========================================================

  Serial.println();

  Serial.print("DIG: ");

  for (int i = 0; i < NUM_SENSORS; i++) {

    Serial.print(sensorDigital[i]);

    if (i < NUM_SENSORS - 1) {
      Serial.print("  ");
    }
  }

  Serial.println();

  delay(200);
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