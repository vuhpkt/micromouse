#ifndef ENCODER_H
#define ENCODER_H

#include <Arduino.h>
#include <driver/pcnt.h>

class Encoder {
public:
  Encoder(int gpio, pcnt_unit_t pcntUnit);

  bool begin();
  void poll();
  int totalCounts();
  void reset();

private:
  int pin;                     // GPIO nhận xung (C1 hoặc C2)
  pcnt_unit_t unit;            // PCNT unit (PCNT_UNIT_0..7)
  volatile int total = 0;      // tổng số xung đã đếm (kể từ reset)
  const int filter_ns = 1000;  // thời gian lọc nhiễu (ns), mặc định 1000 ns

  int readAndClear();
};

#endif