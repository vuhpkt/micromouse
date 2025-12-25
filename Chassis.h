// File: Chassis.h
#ifndef CHASSIS_H
#define CHASSIS_H

#include "Motor.h"
#include "Encoder.h"
#include "config.h"

class Chassis {
public:
  // Constructor nhận vào địa chỉ của 2 motor và 2 encoder
  Chassis(Motor* mLeft, Motor* mRight, Encoder* eLeft, Encoder* eRight);

  // Hàm chạy thẳng một khoảng cách (cm)
  // speed: tốc độ tối đa (0-1023)
  void frontCalibrate();
  void moveStraight(int targetTicks, int speed, bool stopAtEnd = true);
  void moveBackward(int speed);
  void turnRight(int targetTicks, int speed, bool stopAtEnd = true);
  void turnLeft(int targetTicks, int speed, bool stopAtEnd = true);
  void brake();
  // Hàm xoay tại chỗ (sẽ làm sau, nhưng giữ chỗ ở đây)
  void turn(float angleDeg, int speed);
  void slalomTurn(int radius_mm, int maxSpeed, bool isRight);

private:
  Motor* motorL;
  Motor* motorR;
  Encoder* encL;
  Encoder* encR;

  // Hàm hỗ trợ tính toán điều khiển PID đơn giản
  void drivePID(long targetTicks, int maxSpeed, char dir);
};

#endif