#include <Servo.h>

Servo myservo;

void setup() {
  myservo.write(0);   // Set target angle to 0 degrees before attaching
  myservo.attach(A5);  // Signal wire on digital pin 9
}

void loop() {
  // Leave empty to hold the zero position
}
