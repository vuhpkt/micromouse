#include "config.h"
#include "Encoder.h"
#include <Arduino.h>
#include <driver/pcnt.h>

Encoder::Encoder(int gpio, pcnt_unit_t pcntUnit)
  : pin(gpio), unit(pcntUnit) {}

bool Encoder::begin() {
  pinMode(pin, INPUT);

  pcnt_config_t cfg = {};
  cfg.pulse_gpio_num = pin;               // xung đầu vào từ kênh C1/C2
  cfg.ctrl_gpio_num = PCNT_PIN_NOT_USED;  // không dùng chân điều khiển/hướng
  cfg.unit = unit;
  cfg.channel = PCNT_CHANNEL_0;

  cfg.pos_mode = PCNT_COUNT_INC;    // +1 ở cạnh lên
  cfg.neg_mode = PCNT_COUNT_DIS;    // bỏ qua cạnh xuống
  cfg.lctrl_mode = PCNT_MODE_KEEP;  // không dùng
  cfg.hctrl_mode = PCNT_MODE_KEEP;  // không dùng

  // Giới hạn bộ đếm 16-bit (ta sẽ poll thường xuyên nên hiếm khi chạm ngưỡng)
  cfg.counter_h_lim = 32767;
  cfg.counter_l_lim = -32768;

  if (pcnt_unit_config(&cfg) != ESP_OK) return false;

  // Lọc nhiễu phần cứng (ns) – 1000 ns (1 µs) là điểm khởi đầu tốt
  pcnt_set_filter_value(unit, filter_ns);
  pcnt_filter_enable(unit);

  pcnt_counter_pause(unit);
  pcnt_counter_clear(unit);
  pcnt_counter_resume(unit);

  return true;
}

int Encoder::readAndClear() {
  int16_t v;
  pcnt_get_counter_value(unit, &v);
  pcnt_counter_clear(unit);
  return v;
}

void Encoder::poll() {
  total += readAndClear();
}

int Encoder::totalCounts() {
  poll();
  return total;
}

void Encoder::reset() {
  total = 0;
  pcnt_counter_clear(unit);
}
