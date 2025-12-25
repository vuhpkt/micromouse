#ifndef CONFIG_H
#define CONFIG_H

#define AIN1 27
#define AIN2 14
#define PWMA 13  // PWM OK

#define BIN1 33
#define BIN2 25
#define PWMB 32  // PWM OK

#define STBY 26

#define PWM_FREQ_HZ 20000  // 20 kHz cho êm tai
#define PWM_RES_BITS 10    // 10-bit -> duty 0..1023
#define PWM_MAX_DUTY ((1 << PWM_RES_BITS) - 1)

#define ENC_A 18
#define ENC_B 34

#define TCA_ADDR 0x70 

// --- THÔNG SỐ VẬT LÝ ROBOT ---
const float WHEEL_DIAMETER_MM = 34.0;  // Đường kính bánh xe (ví dụ: 34mm)
const float ENCODER_CPR = 362;      // Số xung trên 1 vòng quay bánh xe (sau hộp số)
// Lưu ý: CPR = (PPR của encoder) * (Tỷ số truyền) * (4 nếu dùng chế độ 4 cạnh xung)

// Công thức tính: Số xung trên 1 cm
// Chu vi = PI * Đường kính
// Xung/cm = CPR / (Chu vi / 10)
const float TICKS_PER_CM = ENCODER_CPR / (3.14*WHEEL_DIAMETER_MM/10); // ~33.35

#endif