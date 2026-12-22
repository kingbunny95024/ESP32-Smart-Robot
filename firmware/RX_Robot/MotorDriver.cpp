#include "MotorDriver.h"

#include "Config.h"

namespace {

void writeMotor(uint8_t pinIn1, uint8_t pinIn2, uint8_t pinPwm, int speed) {
  const int limitedSpeed = constrain(speed, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
  if (limitedSpeed == 0) {
    digitalWrite(pinIn1, LOW);
    digitalWrite(pinIn2, LOW);
    ledcWrite(pinPwm, 0);
    return;
  }

  digitalWrite(pinIn1, limitedSpeed > 0 ? HIGH : LOW);
  digitalWrite(pinIn2, limitedSpeed > 0 ? LOW : HIGH);
  ledcWrite(pinPwm, abs(limitedSpeed));
}

}  // namespace

bool motorBegin() {
  pinMode(PIN_MOTOR_LEFT_IN1, OUTPUT);
  pinMode(PIN_MOTOR_LEFT_IN2, OUTPUT);
  pinMode(PIN_MOTOR_RIGHT_IN1, OUTPUT);
  pinMode(PIN_MOTOR_RIGHT_IN2, OUTPUT);
  pinMode(PIN_MOTOR_STANDBY, OUTPUT);

  const bool leftPwmReady = ledcAttach(
      PIN_MOTOR_LEFT_PWM, MOTOR_PWM_FREQUENCY_HZ, MOTOR_PWM_RESOLUTION_BITS);
  const bool rightPwmReady = ledcAttach(
      PIN_MOTOR_RIGHT_PWM, MOTOR_PWM_FREQUENCY_HZ, MOTOR_PWM_RESOLUTION_BITS);

  motorStop();
  return leftPwmReady && rightPwmReady;
}

void motorWrite(int leftSpeed, int rightSpeed) {
  const int limitedLeft = constrain(leftSpeed, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
  const int limitedRight = constrain(rightSpeed, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);

  if (limitedLeft == 0 && limitedRight == 0) {
    motorStop();
    return;
  }

  digitalWrite(PIN_MOTOR_STANDBY, HIGH);
  writeMotor(PIN_MOTOR_LEFT_IN1, PIN_MOTOR_LEFT_IN2, PIN_MOTOR_LEFT_PWM, limitedLeft);
  writeMotor(PIN_MOTOR_RIGHT_IN1, PIN_MOTOR_RIGHT_IN2, PIN_MOTOR_RIGHT_PWM, limitedRight);
}

void motorStop() {
  ledcWrite(PIN_MOTOR_LEFT_PWM, 0);
  ledcWrite(PIN_MOTOR_RIGHT_PWM, 0);
  digitalWrite(PIN_MOTOR_LEFT_IN1, LOW);
  digitalWrite(PIN_MOTOR_LEFT_IN2, LOW);
  digitalWrite(PIN_MOTOR_RIGHT_IN1, LOW);
  digitalWrite(PIN_MOTOR_RIGHT_IN2, LOW);
  digitalWrite(PIN_MOTOR_STANDBY, LOW);
}
