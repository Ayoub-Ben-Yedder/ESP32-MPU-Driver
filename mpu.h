#ifndef __MPU_H
#define __MPU_H
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include <math.h>
 
#define RAD_TO_DEG 57.2957795f

// COMPLEMENTARY FILTER PARAMS
#define ALPHA 0.98f
// KALMAN FILTER PARAMS
#define Q_ANGLE     0.001f
#define Q_BIAS      0.003f
#define R_MEASURE   0.03f

#define ACCEL_XOUT_H 0x3B
#define GYRO_XOUT_H  0x43
#define GYRO_CONFIG  0x1B

typedef struct { 
    float x;
    float y;
    float z;
} mpu_axis3_t;

typedef struct {
    float roll;
    float pitch;
    float yaw;
} mpu_orientation_t;

typedef enum {
    MPU_ACCEL_2G,
    MPU_ACCEL_4G,
    MPU_ACCEL_8G,
    MPU_ACCEL_16G
} mpu_accel_range_t;

typedef enum {
    MPU_GYRO_250DPS,
    MPU_GYRO_500DPS,
    MPU_GYRO_1000DPS,
    MPU_GYRO_2000DPS
} mpu_gyro_range_t;

typedef struct {
    i2c_master_dev_handle_t hmpu;
    mpu_accel_range_t accel_range;
    mpu_gyro_range_t gyro_range;
    mpu_axis3_t gyro_bias;
} mpu_t;

typedef enum {
    MPU_FILTER_NONE,
    MPU_FILTER_COMPLEMENTARY,
    MPU_FILTER_KALMAN
} mpu_filter_t;

esp_err_t mpu_init(mpu_t* mpu);
esp_err_t mpu_calibrate(mpu_t* mpu, uint16_t samples);
esp_err_t mpu_read_accel(mpu_t* mpu, mpu_axis3_t* accel);
esp_err_t mpu_read_gyro(mpu_t* mpu, mpu_axis3_t* gyro);
esp_err_t mpu_get_orientation(mpu_t *mpu, mpu_orientation_t *orientation, float dt, mpu_filter_t filter);

#endif // __MPU_H