#include <Wire.h>

#define AS5600_ADDR 0x36
#define RAW_ANGLE_H 0x0C

void setup() {
  Serial.begin(115200);
  Wire.begin(8, 9); // SDA=GPIO8, SCL=GPIO9
}

void loop() {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(RAW_ANGLE_H);
  Wire.endTransmission(false);
  Wire.requestFrom(AS5600_ADDR, 2);

  uint16_t angle = (Wire.read() << 8) | Wire.read();
  float degrees = angle * 360.0 / 4096.0;

  Serial.printf("Angle: %.2f°\n", degrees);
  delay(100);
}