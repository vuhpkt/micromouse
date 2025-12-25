#ifndef TCA_H
#define TCA_H

#include <VL53L0X.h>

extern VL53L0X tof[4];
extern int tofDis[4];
extern int tofOffset[4];

void readAllSensors();
void tcaSelect(uint8_t channel);
bool isWallLeft();
bool isWallFront();
bool isWallRight();
int distanceDir(int i);

#endif