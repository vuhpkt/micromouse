#include "Global.h"
#include <BluetoothSerial.h>

BluetoothSerial SerialBT;

const int dx[4] = { 0, 1, 0, -1 };
const int dy[4] = { 1, 0, -1, 0 };

char dirChar(int d) {
  static const char* m = "nesw";
  return m[d];
}

void waitForBt(char cmd) {
  while (SerialBT.available()) SerialBT.read();
  while (true) {
    delay(500);
    if (SerialBT.available()) {
      char input = SerialBT.read();
      if (input == cmd) {
        break;
      }
    }
  }

  digitalWrite(2, HIGH);  // Bật đèn báo hiệu đã nhận
  delay(500);             // Dừng một chút để ổn định
  digitalWrite(2, LOW);
}