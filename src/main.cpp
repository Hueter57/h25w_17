#include <Arduino.h>

#include <BNO055.hpp>

BNO055 bno055sensor{2};

void setup(void) {
  Serial.begin(9600);
  bno055sensor.setup();
}

void loop(void) {
}
