#include "Mouse.h"
#include "Global.h"
#include "Chassis.h"

Mouse::Mouse(Chassis* c) {
  x = 0;
  y = 0;
  dir = NORTH;
  this->chassis = c;
}

void Mouse::turnLeft() {
  chassis->turnLeft(TICKS_PER_90_DEG, 500);
  dir = (dir + 3) % 4;
}

void Mouse::turnRight() {
  chassis->turnRight(TICKS_PER_90_DEG, 500);
  dir = (dir + 1) % 4;
}

void Mouse::turnAround() {
  chassis->turnRight(TICKS_PER_180_DEG, 500);
  dir = (dir + 2) % 4;
}

void Mouse::face(int d) {
  int diff = (d - dir + 4) % 4;
  if (diff == 1) turnRight();
  else if (diff == 2) turnAround();
  else if (diff == 3) turnLeft();
}

void Mouse::stepForward() {
  chassis->moveStraight(612, 500);
  x += dx[dir];
  y += dy[dir];
}