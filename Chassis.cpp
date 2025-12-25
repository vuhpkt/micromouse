// File: Chassis.cpp
#include "Chassis.h"
#include "Tca.h"
#include "Global.h"
#include <Arduino.h>  // Cho hàm abs(), constrain(), delay()

int getTargetVelocity(int currentPulses, int totalPulses, int minSpeed, int maxSpeed);
int map(int x, int in_min, int in_max, int out_min, int out_max);

Chassis::Chassis(Motor* mLeft, Motor* mRight, Encoder* eLeft, Encoder* eRight) {
  motorL = mLeft;
  motorR = mRight;
  encL = eLeft;
  encR = eRight;
}

void Chassis::frontCalibrate() {
  unsigned long startTime = millis();

  // Timeout 5 giây
  while (millis() - startTime < 5000) {

    // 1. Đọc cảm biến
    readAllSensors();

    int distL = tofDis[0];
    int distR = tofDis[3];

    // An toàn: Nếu mất tường thì thoát
    if (distL > 300 || distR > 300) break;

    // 2. Tính sai số
    int errorAngle = distL - distR;  // Sai số góc

    // 3. Điều kiện dừng: Sai số nhỏ thì dừng
    if (abs(errorAngle) <= 5) {
      motorL->brake();
      motorR->brake();
      delay(100);
      break;
    }

    // 4. Tính toán điều khiển (P-Controller)
    // Kp có thể cần giảm xuống nếu xe bị lắc do PWM min = 200 khá mạnh
    int Kp_rot = 10;
    int Kp_lin = 5;

    int rotFix = errorAngle * Kp_rot;

    // 5. Trộn tín hiệu
    int pL = rotFix;
    int pR = -rotFix;

    // 6. GIỚI HẠN PWM TRONG KHOẢNG [200, 400]
    int minPWM = 300;
    int maxPWM = 500;

    // Xử lý Motor Trái
    if (pL > 0) {
      pL = constrain(pL, minPWM, maxPWM);  // Ép về khoảng [200, 400]
    } else if (pL < 0) {
      pL = constrain(pL, -maxPWM, -minPWM);  // Ép về khoảng [-400, -200]
    }

    // Xử lý Motor Phải
    if (pR > 0) {
      pR = constrain(pR, minPWM, maxPWM);
    } else if (pR < 0) {
      pR = constrain(pR, -maxPWM, -minPWM);
    }

    // Nếu pL hoặc pR == 0 thì giữ nguyên là 0 (hoặc bạn có thể ép về minPWM nếu muốn luôn di chuyển)

    motorL->setSpeed(pL);
    motorR->setSpeed(pR);

    delay(10);
  }

  // Dừng hẳn sau khi thoát vòng lặp
  motorL->stop();
  motorR->stop();
  Serial.printf("FL : %d \n FR : %d \n", tofDis[0], tofDis[3]);
}

void Chassis::moveStraight(int targetTicks, int maxSpeed, bool stopAtEnd) {
  drivePID(targetTicks - 6, maxSpeed, 'F');
  if (stopAtEnd) {
    motorL->brake();
    motorR->brake();
    delay(400);
    motorL->stop();
    motorR->stop();
  } else {
    motorL->stop();
    motorR->stop();
  }
}

void Chassis::moveBackward(int speed) {
  motorL->setSpeed(-speed);
  motorR->setSpeed(-speed);
  delay(500);
  motorL->stop();
  motorR->stop();
}

void Chassis::turnRight(int targetTicks, int maxSpeed, bool stopAtEnd) {
  drivePID(targetTicks - 9, maxSpeed, 'R');
  if (stopAtEnd) {
    motorL->brake();
    motorR->brake();
    delay(400);
    motorL->stop();
    motorR->stop();
  } else {
    motorL->stop();
    motorR->stop();
  }
}

void Chassis::turnLeft(int targetTicks, int maxSpeed, bool stopAtEnd) {
  drivePID(targetTicks - 9, maxSpeed, 'L');
  if (stopAtEnd) {
    motorL->brake();
    motorR->brake();
    delay(400);
    motorL->stop();
    motorR->stop();
  } else {
    motorL->stop();
    motorR->stop();
  }
}

void Chassis::brake() {
  motorL->brake();
  motorR->brake();
  delay(400);
  motorL->stop();
  motorR->stop();
}

void Chassis::drivePID(long targetTicks, int maxSpeed, char dir) {
  encL->reset();
  encR->reset();
  int leftCounts = 0;
  int rightCounts = 0;

  long distanceLeft = targetTicks;

  // --- CẤU HÌNH ---
  float Kp_enc_head = 6.0;  // Hệ số giữ thẳng bằng Encoder (Backup)
  float Kp_wall = 3.0;      // Hệ số căn tường TOF (Cần tinh chỉnh)
  int minSpeed = 150;       // Tốc độ cơ bản

  int filterL = 0, filterR = 0;
  float alpha = 0.6;       // 0.6 tin tưởng cái mới, 0.4 tin tưởng cái cũ (giảm rung)
  int MAX_WALL_DIST = 80;  // mm (Nếu xa hơn mức này coi như mất tường)
  int leftPwm, rightPwm;

  while (distanceLeft > 0) {
    int currentAvg = (leftCounts + rightCounts) / 2;

    int baseSpeed = getTargetVelocity(currentAvg, targetTicks, minSpeed, maxSpeed);
    int adjust = 0;

    bool useWall = dir == 'F';
    // bool useWall = false;
    if (useWall) {
      readAllSensors();
      int rawL = tofDis[1];
      int rawR = tofDis[2];
      if (tofDis[0] < 45) break;
      if (rawL < MAX_WALL_DIST && rawR > MAX_WALL_DIST) rawR = 75;
      else if (rawL > MAX_WALL_DIST && rawR < MAX_WALL_DIST) rawL = 75;
      if (rawL < MAX_WALL_DIST && rawR < MAX_WALL_DIST) {
        if (filterL == 0) {
          filterL = rawL;
          filterR = rawR;
        } else {
          filterL = alpha * rawL + (1.0 - alpha) * filterL;
          filterR = alpha * rawR + (1.0 - alpha) * filterR;
        }
        float error = filterL - filterR;
        if (abs(error) < 4) {
          error = 0;
        }
        adjust = error * Kp_wall;
        // SerialBT->printf("R : %d, Adjust : %d\n", filterR, adjust);
      } else {
        // Mất tường -> Fallback về dùng Encoder
        useWall = false;
      }
    }

    // Nếu không dùng tường (hoặc mất tường), dùng Encoder để giữ thẳng
    if (!useWall) {
      // --- LOGIC ENCODER (BACKUP) ---
      int diff = leftCounts - rightCounts;
      adjust = diff * Kp_enc_head;
    }

    // SerialBT->printf("Adjust : %d\n", adjust);
    switch (dir) {
      case 'F':
        leftPwm = baseSpeed - adjust;
        rightPwm = baseSpeed + adjust;
        break;
      case 'B':
        leftPwm = -(baseSpeed - adjust);
        rightPwm = -(baseSpeed + adjust);
        break;
      case 'R':
        leftPwm = (baseSpeed - adjust);
        rightPwm = -(baseSpeed + adjust);
        break;
      case 'L':
        leftPwm = -(baseSpeed - adjust);
        rightPwm = (baseSpeed + adjust);
        break;
    }

    if (leftPwm > 1023) leftPwm = 1023;
    if (rightPwm > 1023) rightPwm = 1023;
    motorL->setSpeed(leftPwm);
    motorR->setSpeed(rightPwm);
    delay(2);

    leftCounts = encL->totalCounts();
    rightCounts = encR->totalCounts();
    distanceLeft = targetTicks - (leftCounts + rightCounts) / 2;
    // Serial.printf("Xung cua encoderA : %d, xung cua encoderB : %d, Target speed : %d \n", leftCounts, rightCounts, baseSpeed);
  }

  // 4. PHANH GẤP KHI VỀ ĐÍCH
  // Serial.printf("Xung cua encoderA : %d, xung cua encoderB : %d \n", leftCounts, rightCounts);
}

int map(int x, int in_min, int in_max, int out_min, int out_max) {
  return constrain((x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min, out_min, out_max);
}

int getTargetVelocity(int currentPulses, int totalPulses, int minSpeed, int maxSpeed) {
  int target = 0;
  int rampPulses = min(totalPulses / 2, 200);

  if (currentPulses < rampPulses) {
    target = map(currentPulses, 0, rampPulses, minSpeed, maxSpeed);
  } else if (currentPulses > (totalPulses - rampPulses)) {
    target = map(currentPulses, totalPulses, totalPulses - rampPulses, minSpeed, maxSpeed);
  } else {
    target = maxSpeed;
  }
  return target;
}

// Thêm hàm này vào file Chassis.cpp

void Chassis::slalomTurn(int radius_mm, int maxSpeed, bool isRight) {
  // moveStraight(306, 150, false);
  // 1. Tính toán hình học quãng đường
  // Bán kính quay của từng bánh
  float r_center = (float)radius_mm;
  float r_inner = r_center - 43;
  float r_outer = r_center + 43;

  // Tính quãng đường vòng cung 90 độ (1/4 chu vi) = (2 * PI * R) / 4 = (PI * R) / 2
  float dist_outer_mm = (PI * r_outer) / 2.0;
  float dist_inner_mm = (PI * r_inner) / 2.0;

  // Chuyển đổi sang số xung (Ticks)
  long targetOuterTicks = dist_outer_mm * 3.4;
  long targetInnerTicks = dist_inner_mm * 3.4 + 3;  //Offset

  // Tỷ lệ tốc độ lý thuyết (Ratio)
  float speedRatio = r_outer / r_inner;
  SerialBT.printf("%f\n", speedRatio);
  // 2. Reset Encoder
  encL->reset();
  encR->reset();

  int currentOuter = 0;
  int currentInner = 0;

  // Hệ số P để sửa lỗi đồng bộ 2 bánh
  float Kp_slalom = 6.0;

  int ticksL = 0;
  int ticksR = 0;

  // 3. Vòng lặp điều khiển
  while (currentOuter < targetOuterTicks) {

    // Đọc encoder hiện tại
    ticksL = encL->totalCounts();
    ticksR = encR->totalCounts();

    // Xác định bánh nào là Outer (bánh chính), bánh nào là Inner
    if (isRight) {
      currentOuter = ticksL;  // Rẽ phải -> Bánh Trái đi đường vòng ngoài
      currentInner = ticksR;
    } else {
      currentOuter = ticksR;  // Rẽ trái -> Bánh Phải đi đường vòng ngoài
      currentInner = ticksL;
    }

    // A. Tính tốc độ cho bánh Inner (Dùng hàm ramp có sẵn của bạn để mượt)
    // int innerPWM = getTargetVelocity(currentInner, targetInnerTicks, 150, maxSpeed);  // Min speed 200 để không chết máy
    int innerPWM = 150;

    // B. Tính tốc độ mục tiêu cho bánh Inner dựa trên tỷ lệ
    int targetOuterPWM = innerPWM * speedRatio;

    // C. Tính toán sai số vị trí để sửa lỗi (Encoder Feedback)
    // Theo lý thuyết: innerTicks phải = outerTicks * speedRatio
    long expectedOuter = currentInner * speedRatio;
    long error = expectedOuter - currentOuter;

    // P-Controller để bù trừ tốc độ bánh trong
    int correction = error * Kp_slalom;
    int outerPWM = targetOuterPWM + correction;

    // D. Áp dụng PWM xuống động cơ
    // Constrain PWM
    outerPWM = constrain(outerPWM, 0, 1023);  // Giả sử max PWM là 1023
    innerPWM = constrain(innerPWM, 0, 1023);

    if (isRight) {
      // Rẽ phải: Trái nhanh (Outer), Phải chậm (Inner)
      motorL->setSpeed(outerPWM);
      motorR->setSpeed(innerPWM);
    } else {
      // Rẽ trái: Phải nhanh (Outer), Trái chậm (Inner)
      motorL->setSpeed(innerPWM);
      motorR->setSpeed(outerPWM);
    }

    // Serial debug để tune
    // SerialBT.printf("Out: %d | In: %d | Err: %ld \n", outerPWM, innerPWM, error);

    delay(2);  // Chu kỳ lấy mẫu nhỏ
  }
  SerialBT.printf("Xung cua encoderA : %d, xung cua encoderB : %d \n", ticksL, ticksR);

  motorL->stop();
  motorR->stop();

  // 4. Kết thúc rẽ -> Dừng hoặc chuyển tiếp
  // Nếu muốn nối tiếp đoạn thẳng mượt mà, bạn có thể không cần Brake gấp ở đây
  // moveStraight(306, 300);
}
