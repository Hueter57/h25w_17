#include <Arduino.h>

#include <BNO055.hpp>

BNO055 bno055sensor{2, 4};

void setup(void) {
  Serial.begin(9600);
  bno055sensor.setup();
}

void loop(void) {
  if (Serial.available() > 0) {
    
    char incomingChar = Serial.read();
    
    if (incomingChar == 'p') {
      Serial.println("Recieved: p -> Reset Position!");
      bno055sensor.reset_position();
    } 
    else if (incomingChar == 'o') {
      Serial.println("Recieved: o -> Set Offset!");
      bno055sensor.set_offset();
    }
    else if (incomingChar != '\n' && incomingChar != '\r') {
      Serial.print("Unknown command: ");
      Serial.println(incomingChar);
    }
  }
}
