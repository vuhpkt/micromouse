#pragma once
#include "Global.h"
#include "Chassis.h"


struct Mouse {
    int x, y, dir;

    Chassis* chassis;
    Mouse(Chassis* c); // Constructor

    void turnLeft();
    void turnRight();
    void turnAround();
    
    // Quay về hướng d theo cách ngắn nhất
    void face(int d);
    
    // Đi thẳng và cập nhật tọa độ
    void stepForward();
};