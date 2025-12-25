#include "config.h"
#include "Motor.h"
#include "Encoder.h"
#include "Chassis.h"
#include "Tca.h"
#include "Global.h"
#include "Mouse.h"
#include "Maze.h"
#include "Solver.h"
#include <Wire.h>

const int W = 3, H = 3;

Motor motorA(AIN1, AIN2, PWMA);
Motor motorB(BIN1, BIN2, PWMB);
Encoder encA(ENC_A, PCNT_UNIT_0);
Encoder encB(ENC_B, PCNT_UNIT_1);
Chassis chassis(&motorA, &motorB, &encA, &encB);

Maze M(W, H);
Mouse R(&chassis);
auto goals = getGoalCells(W, H);
enum State {
  IDLE,      // Chờ bấm nút
  SEARCH,    // Chạy khám phá
  RETURN,    // Tự quay về vạch xuất phát
  FAST_RUN,  // Chạy đua tốc độ
  DONE
};
State currentState;

void setupMotors() {
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);

  ledcAttach(PWMA, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttach(PWMB, PWM_FREQ_HZ, PWM_RES_BITS);

  motorA.stop();
  motorB.stop();
}

void setupEncoder() {
  if (!encA.begin()) {
    Serial.println("encA begin() FAILED");
    while (1) delay(1000);
  }
  if (!encB.begin()) {
    Serial.println("encB begin() FAILED");
    while (1) delay(1000);
  }
}

void setupTofs() {
  for (uint8_t i = 0; i < 4; i++) {
    tcaSelect(i);

    if (!tof[i].init()) {
      Serial.print(F("Sensor "));
      Serial.print(i);
      Serial.println(F(" init FAIL (check wiring/power/channel)!"));
    } else {
      tof[i].setTimeout(50);
      tof[i].setMeasurementTimingBudget(33000);

      // Dùng chế độ đo liên tục; khoảng thời gian giữa các lần đo = 0 (auto)
      tof[i].startContinuous(0);

      Serial.print(F("Sensor "));
      Serial.print(i);
      Serial.println(F(" init OK"));
    }
  }
}

bool checkButtonPress() {
  // 1. Kiểm tra xem nút có đang bị đè xuống không (Active LOW)
  if (digitalRead(0) == LOW) {

    // 2. Chờ 50ms để lọc nhiễu (Debounce)
    // Nếu chỉ là nhiễu điện thì nó sẽ hết ngay
    delay(50);

    // 3. Kiểm tra lại lần nữa cho chắc chắn
    if (digitalRead(0) == LOW) {

      // (Tùy chọn) Bật đèn LED báo hiệu đã nhận lệnh nhấn
      digitalWrite(2, HIGH);

      // 4. Vòng lặp chờ thả tay:
      // Chừng nào tay bạn còn giữ nút, code sẽ kẹt ở đây
      while (digitalRead(0) == LOW) {
        delay(10);  // Chờ nhẹ nhàng, không chiếm dụng CPU
      }

      // (Tùy chọn) Tắt đèn LED sau khi thả tay
      digitalWrite(2, LOW);

      // 5. Trả về true: Đã hoàn thành một cú nhấn
      return true;
    }
  }

  // Nếu không nhấn gì cả
  return false;
}

// void control() {
//   char cmd;
//   if (SerialBT.available()) {
//     String input = SerialBT.readStringUntil('\n');
//     input.trim();

//     char cmd;
//     float val;
//     sscanf(input.c_str(), "%c %f", &cmd, &val);
//     switch (cmd) {
//       case 'F':
//         chassis.frontCalibrate();
//         break;
//       case 'B':
//         chassis.slalomTurn(90, 500, true);
//         break;
//       case 'P':
//         chassis.moveStraight(val, 500);
//         break;
//       case 'R':
//         // chassis.turnRight(val, 500);
//         chassis.slalomTurn(90, 500, true);
//         break;
//       case 'L':
//         // chassis.turnLeft(val, 500);
//         chassis.slalomTurn(90, 500, false);
//         break;
//       case 'S':
//         motorA.brake();
//         motorB.brake();
//         break;
//       case 'E':
//         readAllSensors();
//         SerialBT.print("FL: ");
//         SerialBT.print(tofDis[0]);
//         SerialBT.print(" | L: ");
//         SerialBT.print(tofDis[1]);
//         SerialBT.print(" | R: ");
//         SerialBT.print(tofDis[2]);
//         SerialBT.print(" | FR: ");
//         SerialBT.println(tofDis[3]);
//         break;
//     }
//     SerialBT.printf("Xung cua encoderA : %d, xung cua encoderB : %d \n", encA.totalCounts(), encB.totalCounts());
//   }

//   delay(10);
// }

void control() {
  switch (currentState) {
    case DONE:
      SerialBT.printf("Done!!");
      waitForBt('A');
      currentState = FAST_RUN;
      break;
    case IDLE:
      waitForBt('A');
      currentState = SEARCH;
      delay(1000);

      break;
    case SEARCH:
      // Chạy thuật toán FloodFill khám phá
      // Hàm này nên được thiết kế để CÓ THỂ THOÁT RA (không dùng while(true) bên trong)
      // hoặc chạy xong 1 bước thì return để loop() tiếp tục quản lý.
      runByFlood(M, R, goals, true);
      SerialBT.printf("Search done!\n");
      // delay(1000);
      waitForBt('A');
      currentState = RETURN;  // Hoặc chuyển sang RETURN
      break;
    case RETURN:
      returnStart(M, R);
      SerialBT.printf("Return done!\n");
      // delay(1000);
      waitForBt('A');
      currentState = FAST_RUN;
      break;
    case FAST_RUN:
      runSmoothPath(R, shortestConfirmedPath(M, /*sx=*/0, /*sy=*/0, goals));
      currentState = DONE;
      break;
  }
}

void setup() {
  Wire.begin();
  Wire.setClock(400000);
  SerialBT.begin("ESP32_BT_MOTOR");
  Serial.begin(115200);
  setupMotors();
  setupEncoder();
  setupTofs();
  pinMode(0, INPUT_PULLUP);
  pinMode(2, OUTPUT);
}

void loop() {
  control();
  // readAllSensors();
  // Serial.printf("FL : %d \n FR : %d \n", tofDis[1], tofDis[2]);
  // delay(3000);
}
