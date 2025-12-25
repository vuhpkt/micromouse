#include "config.h"
#include "Tca.h"
#include <Wire.h>
#include <VL53L0X.h>
#include <Arduino.h>

VL53L0X tof[4];
int tofDis[4];
int tofOffset[4] = { -80, -40, -50, -5 };

void tcaSelect(uint8_t channel) {
  if (channel > 7) return;
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << channel);  // Ghi bit chọn kênh
  Wire.endTransmission();
  delayMicroseconds(300);    // nhỏ thôi để ổn định chuyển mạch
}

void readAllSensors() {
  for (uint8_t i = 0; i < 4; i++) {
    tcaSelect(i);
    tofDis[i] = tof[i].readRangeContinuousMillimeters() + tofOffset[i];
    // tofDis[i] = tof[i].readRangeSingleMillimeters() + tofOffset[i];

    if (tof[i].timeoutOccurred() || tofDis[i] < 0) {
      Serial.print(" TIMEOUT S");
      Serial.print(i);
      tofDis[i] = 8190;
    }
  }
}

bool isWallLeft() {
  int distanceMm = distanceDir(1);
  if (distanceMm < 90) return true;
  else return false;
}

bool isWallFront() {
  int distanceMm = distanceDir(0);
  if (distanceMm < 90) return true;
  else return false;
}

bool isWallRight() {
  int distanceMm = distanceDir(2);
  if (distanceMm < 90) return true;
  else return false;
}

int distanceDir(int i) {
  tcaSelect(i);
  return tof[i].readRangeContinuousMillimeters() + tofOffset[i];
};
