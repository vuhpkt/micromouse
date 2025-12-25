#pragma once
#include <string>
#include <BluetoothSerial.h>

extern BluetoothSerial SerialBT;
// Định nghĩa vô cực
static const int INF = 1e9;

const int MAX_SPEED = 1000;
const int MIN_SPEED = 250;
const int TICKS_PER_90_DEG = 232;
const int TICKS_PER_180_DEG = 464;

// Hướng
enum Dir { NORTH = 0, EAST = 1, SOUTH = 2, WEST = 3 };

// Khai báo extern để dùng chung, định nghĩa sẽ nằm ở .cpp
extern const int dx[4];
extern const int dy[4];

char dirChar(int d);

void waitForBt(char cmd);