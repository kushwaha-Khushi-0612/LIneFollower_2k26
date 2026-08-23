#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28);

void setup() {

  Serial.begin(115200);

  Wire.begin();

  if (!bno.begin()) {
    Serial.println("BNO055 NOT FOUND");
    while (1);
  }

  delay(1000);

  bno.setExtCrystalUse(true);

  Serial.println("BNO055 OK");
}

void loop() {

  sensors_event_t event;

  bno.getEvent(&event);

  Serial.print("X: ");
  Serial.print(event.orientation.x);

  Serial.print(" | Y: ");
  Serial.print(event.orientation.y);

  Serial.print(" | Z: ");
  Serial.println(event.orientation.z);

  delay(100);
}