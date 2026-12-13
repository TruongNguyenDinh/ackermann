#include <ESP32Servo.h>

Servo myServo;

#define SERVO_PIN 41

#define SERVO_MIN 1200
#define SERVO_MAX 1950

void setup() {
  Serial.begin(115200);

  myServo.setPeriodHertz(50);
  myServo.attach(SERVO_PIN, SERVO_MIN, SERVO_MAX);

  Serial.println("Servo Test Started");
}

void loop() {
  // Min
  myServo.writeMicroseconds(SERVO_MIN);
  Serial.println("PWM: 1200 us");
  delay(5500);

  // Trung tâm
  myServo.writeMicroseconds(1575);
  Serial.println("PWM: 1575 us");
  delay(5500);

  // Max
  myServo.writeMicroseconds(SERVO_MAX);
  Serial.println("PWM: 1950 us");
  delay(5500);
}