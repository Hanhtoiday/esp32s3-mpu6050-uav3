#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c.h"
#include "esp_timer.h"
#include "esp_log.h"

#define I2C_MASTER_SCL_IO           9       // GPIO9 cho SCL
#define I2C_MASTER_SDA_IO           8       // GPIO8 cho SDA
#define I2C_MASTER_NUM              I2C_NUM_0
#define I2C_MASTER_FREQ_HZ          400000  // Fast Mode 400kHz
#define I2C_MASTER_TX_BUF_DISABLE   0
#define I2C_MASTER_RX_BUF_DISABLE   0

#define MPU6050_ADDR                0x68
#define MPU6050_PWR_MGMT_1_REG      0x6B
#define MPU6050_CONFIG_REG          0x1A
#define MPU6050_GYRO_CONFIG_REG     0x1B
#define MPU6050_ACCEL_CONFIG_REG    0x1C
#define MPU6050_ACCEL_XOUT_H_REG    0x3B
#define MPU6050_WHO_AM_I_REG        0x75

#define SAMPLE_PERIOD_US            10000   // Chu ky 100Hz = 10,000 us
#define ALPHA                       0.98f   // He so bo loc bu
#define RAD_TO_DEG                  57.2957795f

static const char *TAG = "UAV3_IMU";

static esp_err_t i2c_master_init(void) {
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
    };
    conf.master.clk_speed = I2C_MASTER_FREQ_HZ;
    esp_err_t err = i2c_param_config(I2C_MASTER_NUM, &conf);
    if (err != ESP_OK) return err;
    return i2c_driver_install(I2C_MASTER_NUM, conf.mode, I2C_MASTER_RX_BUF_DISABLE, I2C_MASTER_TX_BUF_DISABLE, 0);
}

static esp_err_t mpu6050_write_reg(uint8_t reg_addr, uint8_t data) {
    uint8_t write_buf[2] = {reg_addr, data};
    return i2c_master_write_to_device(I2C_MASTER_NUM, MPU6050_ADDR, write_buf, sizeof(write_buf), pdMS_TO_TICKS(100));
}

static esp_err_t mpu6050_read_raw(int16_t *ax, int16_t *ay, int16_t *az, int16_t *gx, int16_t *gy, int16_t *gz) {
    uint8_t reg = MPU6050_ACCEL_XOUT_H_REG;
    uint8_t data[14];
    esp_err_t err = i2c_master_write_read_device(I2C_MASTER_NUM, MPU6050_ADDR, &reg, 1, data, 14, pdMS_TO_TICKS(100));
    if (err != ESP_OK) return err;

    *ax = (int16_t)((data[0] << 8) | data[1]);
    *ay = (int16_t)((data[2] << 8) | data[3]);
    *az = (int16_t)((data[4] << 8) | data[5]);
    *gx = (int16_t)((data[8] << 8) | data[9]);
    *gy = (int16_t)((data[10] << 8) | data[11]);
    *gz = (int16_t)((data[12] << 8) | data[13]);
    return ESP_OK;
}

void imu_estimation_task(void *pvParameters) {
    uint8_t who_am_i = 0;
    uint8_t reg = MPU6050_WHO_AM_I_REG;
    i2c_master_write_read_device(I2C_MASTER_NUM, MPU6050_ADDR, &reg, 1, &who_am_i, 1, pdMS_TO_TICKS(100));
    ESP_LOGI(TAG, "MPU6050 WHO_AM_I = 0x%02X", who_am_i);

    mpu6050_write_reg(MPU6050_PWR_MGMT_1_REG, 0x00);
    mpu6050_write_reg(MPU6050_CONFIG_REG, 0x03);
    mpu6050_write_reg(MPU6050_GYRO_CONFIG_REG, 0x00);
    mpu6050_write_reg(MPU6050_ACCEL_CONFIG_REG, 0x00);
    vTaskDelay(pdMS_TO_TICKS(100));

    ESP_LOGI(TAG, "Dang hieu chuan Gyro Bias... Giu cam bien DUNG YEN!");
    int64_t sum_gx = 0, sum_gy = 0;
    int16_t ax_raw, ay_raw, az_raw, gx_raw, gy_raw, gz_raw;
    const int calib_samples = 1000;

    for (int i = 0; i < calib_samples; i++) {
        if (mpu6050_read_raw(&ax_raw, &ay_raw, &az_raw, &gx_raw, &gy_raw, &gz_raw) == ESP_OK) {
            sum_gx += gx_raw;
            sum_gy += gy_raw;
        }
        esp_rom_delay_us(2000);
    }
    float gx_bias = (float)sum_gx / calib_samples;
    float gy_bias = (float)sum_gy / calib_samples;
    ESP_LOGI(TAG, "Hieu chuan xong! Bias Gx=%.2f, Gy=%.2f", gx_bias, gy_bias);

    printf("Sample,dt_ms,Latency_us,Roll_deg,Pitch_deg\n");

    float roll = 0.0f, pitch = 0.0f;
    uint32_t sample_count = 0;
    int64_t last_time = esp_timer_get_time();

    while (1) {
        int64_t now = esp_timer_get_time();
        int64_t elapsed = now - last_time;

        if (elapsed >= SAMPLE_PERIOD_US) {
            int64_t t_start = esp_timer_get_time();
            float dt = (float)elapsed / 1000000.0f;
            last_time = now;

            if (mpu6050_read_raw(&ax_raw, &ay_raw, &az_raw, &gx_raw, &gy_raw, &gz_raw) == ESP_OK) {
                float ax = (float)ax_raw / 16384.0f;
                float ay = (float)ay_raw / 16384.0f;
                float az = (float)az_raw / 16384.0f;

                float gx = ((float)gx_raw - gx_bias) / 131.0f;
                float gy = ((float)gy_raw - gy_bias) / 131.0f;

                float roll_acc  = atan2f(ay, az) * RAD_TO_DEG;
                float pitch_acc = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;

                roll  = ALPHA * (roll + gx * dt) + (1.0f - ALPHA) * roll_acc;
                pitch = ALPHA * (pitch + gy * dt) + (1.0f - ALPHA) * pitch_acc;

                int64_t latency_us = esp_timer_get_time() - t_start;
                sample_count++;

                printf("%lu,%.3f,%lld,%.2f,%.2f\n", 
                       sample_count, dt * 1000.0f, latency_us, roll, pitch);
            }
        } else {
            if ((SAMPLE_PERIOD_US - elapsed) > 1500) {
                vTaskDelay(1);
            }
        }
    }
}

void app_main(void) {
    ESP_ERROR_CHECK(i2c_master_init());
    xTaskCreatePinnedToCore(imu_estimation_task, "imu_task", 4096, NULL, 5, NULL, 1);
}
