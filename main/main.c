#include <stdint.h>
#include <math.h>
#define RAD_TO_DEG 57.2957795f
// Hàm quy đổi dữ liệu thô (LSB) sang đơn vị vật lý (g và deg/s)
void ConvertRawToPhysical(
    int16_t ax_raw, int16_t ay_raw, int16_t az_raw,
    int16_t gx_raw, int16_t gy_raw,
    float gx_bias, float gy_bias,
    float *ax, float *ay, float *az,
    float *gx, float *gy
) {
    *ax = (float)ax_raw / 16384.0f;                 // Dải đo ±2g -> 16384 LSB/g
    *ay = (float)ay_raw / 16384.0f;
    *az = (float)az_raw / 16384.0f;
    *gx = ((float)gx_raw - gx_bias) / 131.0f;       // Dải đo ±250 deg/s -> 131 LSB/(deg/s)
    *gy = ((float)gy_raw - gy_bias) / 131.0f;
}
// Hàm tính góc nghiêng tĩnh từ Accelerometer (đơn vị: độ)
void CalcAccelAngles(float ax, float ay, float az, float *roll_acc, float *pitch_acc) {
    *roll_acc  = atan2f(ay, az) * RAD_TO_DEG;
    *pitch_acc = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
}
