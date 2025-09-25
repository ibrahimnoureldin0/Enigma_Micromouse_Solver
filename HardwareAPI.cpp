#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include "HardwareAPI.h"

#define MOTOR_A_IN1 27
#define MOTOR_A_IN2 14
#define MOTOR_A_PWM 12
#define MOTOR_B_IN1 25
#define MOTOR_B_IN2 33
#define MOTOR_B_PWM 32
#define MOTOR_STBY 26

#define ENCODER_LEFT_A   34
#define ENCODER_LEFT_B   13
#define ENCODER_RIGHT_A   17
#define ENCODER_RIGHT_B  4

#define IR_LEFT_SENSOR   18
#define IR_FRONT_SENSOR  16
#define IR_RIGHT_SENSOR  5

const long COUNTS_PER_CELL         = 18500; 
const float TURN_ANGLE_THRESHOLD   = 88.5f;

float KP = 0.08f;
float KD = 0.50f;

// السرعات
const int BASE_SPEED = 240;
const int TURN_SPEED = 150;

// PWM
const int PWM_FREQ = 5000;
const int PWM_RESOLUTION = 8;
const int PWM_CHANNEL_A = 0;
const int PWM_CHANNEL_B = 1;

// MPU-6050
Adafruit_MPU6050 mpu;
volatile float gyroAngleZ = 0.0f;
float gyroZOffset = 0.0f;
unsigned long prevGyroReadTime = 0;

// إنكودر
volatile long encoderLeftCount  = 0;
volatile long encoderRightCount = 0;

// دوال داخلية
static inline int clamp255(int v){ if (v<0) return 0; if (v>255) return 255; return v; }
void setMotorSpeeds(int left, int right);
void stopMotors();
void resetEncoders();
void updateGyro();
void IRAM_ATTR updateEncoderLeft();
void IRAM_ATTR updateEncoderRight();

// --== تهيئة العتاد ==--
void API_initializeHardware() {
  // تهيئة المحركات
  pinMode(MOTOR_STBY, OUTPUT);
  pinMode(MOTOR_A_IN1, OUTPUT); pinMode(MOTOR_A_IN2, OUTPUT);
  pinMode(MOTOR_B_IN1, OUTPUT); pinMode(MOTOR_B_IN2, OUTPUT);
  digitalWrite(MOTOR_STBY, HIGH);

  ledcSetup(PWM_CHANNEL_A, PWM_FREQ, PWM_RESOLUTION);
  ledcSetup(PWM_CHANNEL_B, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(MOTOR_A_PWM, PWM_CHANNEL_A);
  ledcAttachPin(MOTOR_B_PWM, PWM_CHANNEL_B);

  // تهيئة حساسات IR الرقمية
  pinMode(IR_LEFT_SENSOR, INPUT);
  pinMode(IR_FRONT_SENSOR, INPUT);
  pinMode(IR_RIGHT_SENSOR, INPUT);
  
  // تهيئة المشفرات
  pinMode(ENCODER_LEFT_A,  INPUT_PULLUP);
  pinMode(ENCODER_LEFT_B,  INPUT_PULLUP);
  pinMode(ENCODER_RIGHT_A, INPUT_PULLUP);
  pinMode(ENCODER_RIGHT_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT_A),  updateEncoderLeft,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_RIGHT_A), updateEncoderRight, CHANGE);
  
  // تهيئة MPU-6050
  Wire.begin();
  if (!mpu.begin()) {
    Serial.println("Failed to find MPU6050 chip");
    while (1) { delay(10); }
  }
  Serial.println("MPU6050 Found!");
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  Serial.println("Calibrating Gyro... Do not move the mouse!");
  delay(1000);
  float totalError = 0;
  for(int i=0; i<2000; i++){
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    totalError += g.gyro.z;
    delay(1);
  }
  gyroZOffset = totalError / 2000.0;
  Serial.print("Gyro Z offset: ");
  Serial.println(gyroZOffset);
  prevGyroReadTime = micros();
}



bool API_wallFront(){ return (digitalRead(IR_FRONT_SENSOR) == LOW); }
bool API_wallLeft() { return (digitalRead(IR_LEFT_SENSOR)  == LOW); }
bool API_wallRight(){ return (digitalRead(IR_RIGHT_SENSOR) == LOW); }
// -- END: نهاية التعديل --

void API_moveForward() {
  resetEncoders();
  const unsigned long MAX_MS = 4000;
  unsigned long start = millis();
  float prevError = 0;
  
  while (((encoderLeftCount + encoderRightCount) / 2) < COUNTS_PER_CELL) {
    if (API_wallFront()) break;
    float error = float(encoderLeftCount - encoderRightCount);
    float correction = (KP * error) + (KD * (error - prevError));
    prevError = error;
    int leftPWM  = clamp255(int(BASE_SPEED - correction));
    int rightPWM = clamp255(int(BASE_SPEED + correction));
    setMotorSpeeds(leftPWM, rightPWM);
    if (millis() - start > MAX_MS) break;
    delay(10);
  }
  stopMotors();
  delay(120);
}

void API_turnRight() {
  gyroAngleZ = 0; // إعادة تعيين زاوية الجيرو
  prevGyroReadTime = micros();
  setMotorSpeeds(TURN_SPEED, -TURN_SPEED);
  
  while (gyroAngleZ > -TURN_ANGLE_THRESHOLD) {
    updateGyro(); // تحديث مستمر للزاوية
  }
  
  stopMotors();
  delay(120);
}

void API_turnLeft() {
  gyroAngleZ = 0; // إعادة تعيين زاوية الجيرو
  prevGyroReadTime = micros();
  setMotorSpeeds(-TURN_SPEED, TURN_SPEED);
  
  while (gyroAngleZ < TURN_ANGLE_THRESHOLD) {
    updateGyro(); // تحديث مستمر للزاوية
  }
  
  stopMotors();
  delay(120);
}

void API_alignFront(int max_ms) {
  unsigned long start = millis();
  while (!API_wallFront()) {
    setMotorSpeeds(80, 80);
    if (millis() - start > (unsigned long)max_ms) break;
    delay(5);
  }
  stopMotors();
}

void API_halt(){ stopMotors(); }

// --== أدوات داخلية ==--
void resetEncoders(){ encoderLeftCount = 0; encoderRightCount = 0; }

void stopMotors() {
  digitalWrite(MOTOR_A_IN1, LOW); digitalWrite(MOTOR_A_IN2, LOW);
  digitalWrite(MOTOR_B_IN1, LOW); digitalWrite(MOTOR_B_IN2, LOW);
  ledcWrite(PWM_CHANNEL_A, 0);    ledcWrite(PWM_CHANNEL_B, 0);
}

void setMotorSpeeds(int leftSpeed, int rightSpeed) {
  int absLeft = clamp255(abs(leftSpeed));
  int absRight = clamp255(abs(rightSpeed));

  digitalWrite(MOTOR_A_IN1, (leftSpeed  > 0) ? HIGH : LOW);
  digitalWrite(MOTOR_A_IN2, (leftSpeed  > 0) ? LOW  : HIGH);
  ledcWrite(PWM_CHANNEL_A, absLeft);

  digitalWrite(MOTOR_B_IN1, (rightSpeed > 0) ? HIGH : LOW);
  digitalWrite(MOTOR_B_IN2, (rightSpeed > 0) ? LOW  : HIGH);
  ledcWrite(PWM_CHANNEL_B, absRight);
}

void updateGyro() {
  unsigned long now = micros();
  float dt = (now - prevGyroReadTime) / 1000000.0f;
  prevGyroReadTime = now;
  
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  
  float gyroZ = g.gyro.z - gyroZOffset;
  gyroAngleZ += gyroZ * (180.0 / M_PI) * dt; // تحويل من راديان/ثانية إلى درجة
}

// ISR إنكودر
void IRAM_ATTR updateEncoderLeft() {
  if (digitalRead(ENCODER_LEFT_B) != digitalRead(ENCODER_LEFT_A)) encoderLeftCount++;
  else                                                             encoderLeftCount--;
}
void IRAM_ATTR updateEncoderRight() {
  if (digitalRead(ENCODER_RIGHT_B) != digitalRead(ENCODER_RIGHT_A)) encoderRightCount++;
  else                                                              encoderRightCount--;
}