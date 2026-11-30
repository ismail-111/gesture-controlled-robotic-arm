# gesture-controlled-robotic-arm
Designed a robotic arm using flex sensors and gyroscope-based motion sensing, capable of recognising gestures and converting sign language into text for improved accessibility.
#include <Wire.h>
#include <Servo.h>

// MPU6050 I2C address & registers
const uint8_t MPU_ADDR     = 0x68;
const uint8_t PWR_MGMT_1   = 0x6B;
const uint8_t ACCEL_XOUT_H = 0x3B;

// analog pins for 4 flex sensors (thumb, index, middle, ring)
const int FLEX_PINS[4] = {A0, A1, A2, A3};

// PWM pins for 5 servos (4 fingers + wrist rotation)
const int SERVO_PINS[5] = {3, 5, 6, 9, 10};
Servo armServos[5];

// calibrated ADC limits for straight vs bent flex sensors (tune per sensor)
const int FLEX_MIN[4] = {420, 410, 430, 415};
const int FLEX_MAX[4] = {780, 770, 790, 765};

int flexFiltered[4] = {0, 0, 0, 0};
String lastGesture = "";

void initMpu6050() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(PWR_MGMT_1);
  Wire.write(0x00); // wake up MPU6050
  Wire.endTransmission(true);
}

int16_t readAccelX() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(ACCEL_XOUT_H);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, (uint8_t)2, (uint8_t)true);
  return (Wire.read() << 8) | Wire.read();
}

int readSmoothedAdc(int pin, int samples = 8) {
  long sum = 0;
  for (int i = 0; i < samples; i++) {
    sum += analogRead(pin);
    delayMicroseconds(250);
  }
  return (int)(sum / samples);
}

String decodeSignLanguage(const int bendPct[4]) {
  // simple threshold lookup for accessibility text output
  bool f0 = bendPct[0] > 60; // thumb bent
  bool f1 = bendPct[1] > 60; // index bent
  bool f2 = bendPct[2] > 60; // middle bent
  bool f3 = bendPct[3] > 60; // ring bent

  if (!f0 && !f1 && !f2 && !f3) return "HELLO / OPEN";
  if (f0 && f1 && f2 && f3)    return "STOP / YES";
  if (f0 && !f1 && f2 && f3)   return "ONE / ATTENTION";
  if (!f0 && !f1 && f2 && f3)  return "HELP";
  return "";
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  initMpu6050();

  for (int i = 0; i < 5; i++) {
    armServos[i].attach(SERVO_PINS[i]);
    armServos[i].write(90);
  }

  Serial.println("Gesture Robotic Arm & Sign Translator Ready");
}

void loop() {
  int bendPct[4];

  // 1. Read flex sensors, filter noise, and drive finger servos
  for (int i = 0; i < 4; i++) {
    int raw = readSmoothedAdc(FLEX_PINS[i]);
    flexFiltered[i] = (flexFiltered[i] * 3 + raw) / 4; // IIR low-pass filter

    int angle = map(flexFiltered[i], FLEX_MIN[i], FLEX_MAX[i], 0, 170);
    angle = constrain(angle, 0, 170);
    armServos[i].write(angle);

    bendPct[i] = map(angle, 0, 170, 0, 100);
  }

  // 2. Read wrist tilt from IMU over I2C and drive wrist servo
  int16_t ax = readAccelX();
  int wristAngle = map(constrain(ax, -16000, 16000), -16000, 16000, 20, 160);
  armServos[4].write(wristAngle);

  // 3. Print translated sign-language text only when gesture changes
  String gesture = decodeSignLanguage(bendPct);
  if (gesture.length() > 0 && gesture != lastGesture) {
    lastGesture = gesture;
    Serial.print("SIGN_TEXT: ");
    Serial.println(gesture);
  }

  delay(25); // ~40 Hz control loop
}
