#include "Motor.h"
#include "config.h"
#include <Arduino.h>

// 1. Định nghĩa Constructor
// Cú pháp: TenLop::TenConstructor(tham_so) : danh_sach_khoi_tao { ... code ... }
Motor::Motor(int IN1, int IN2, int PWM_CHANNEL) : inPin1(IN1), inPin2(IN2), pwmChannel(PWM_CHANNEL) {
  pinMode(inPin1, OUTPUT);
  pinMode(inPin2, OUTPUT);
}

// 2. Định nghĩa hàm setSpeed
// Cú pháp: KieuTraVe TenLop::TenHam(tham_so) { ... code ... }
void Motor::setSpeed(int pwm) {
  int duty = abs(pwm);

  if (pwm > 0) {
    digitalWrite(inPin1, HIGH);
    digitalWrite(inPin2, LOW);
    ledcWrite(pwmChannel, duty);
  } else if (pwm < 0) {
    digitalWrite(inPin1, LOW);
    digitalWrite(inPin2, HIGH);
    ledcWrite(pwmChannel, duty);
  } else {
    // Coast (thả trôi)
    ledcWrite(pwmChannel, 0);
    digitalWrite(inPin1, LOW);
    digitalWrite(inPin2, LOW);
  }
}

// 3. Định nghĩa hàm brake
void Motor::brake() {
  digitalWrite(inPin1, HIGH);
  digitalWrite(inPin2, HIGH);
  // Bạn có thể muốn set một mức duty cụ thể cho phanh
  ledcWrite(pwmChannel, 1023);  // Giả sử 10-bit resolution
}

// 4. Định nghĩa hàm stop
void Motor::stop() {
  setSpeed(0);
}


