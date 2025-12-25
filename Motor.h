#ifndef MOTOR_H
#define MOTOR_H

class Motor {
public:  // Các thành phần "công khai" (file .ino có thể gọi)

  // 1. Khai báo Constructor (hàm khởi tạo)
  Motor(int IN1, int IN2, int PWM_CHANNEL);

  // 2. Khai báo các hàm điều khiển
  void setSpeed(int pwm);
  void brake();
  void stop();

private:  // Các biến "nội bộ" (file .ino không cần và không nên thấy)

  // 3. Biến thành viên (member variables)
  int inPin1;
  int inPin2;
  int pwmChannel;  // Đổi tên thành "channel" cho rõ nghĩa (vì dùng ledcWrite)
};

#endif