#include "mpu.h"
 
esp_err_t mpu_init(mpu_t *mpu)
{
    uint8_t mpu_cfg[] = {GYRO_CONFIG, (uint8_t)(mpu->gyro_range << 3), (uint8_t)(mpu->accel_range << 3)};
    esp_err_t ret = i2c_master_transmit(mpu->hmpu, mpu_cfg, sizeof(mpu_cfg), -1);
    if (ret != ESP_OK) return ret;
    
    return ESP_OK;
}

esp_err_t mpu_calibrate(mpu_t *mpu, uint16_t samples)
{
    if (samples == 0)
        return ESP_ERR_INVALID_ARG;
    mpu->gyro_bias.x = 0;
    mpu->gyro_bias.y = 0;
    mpu->gyro_bias.z = 0;
    mpu_axis3_t tmp;
    mpu_axis3_t sum = (mpu_axis3_t){
        .x = 0,
        .y = 0,
        .z = 0,
    };

    for (int i = 0; i < samples; i++)
    {
        mpu_read_gyro(mpu, &tmp);
        sum.x += tmp.x;
        sum.y += tmp.y;
        sum.z += tmp.z;
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    mpu->gyro_bias.x = sum.x / samples;
    mpu->gyro_bias.y = sum.y / samples;
    mpu->gyro_bias.z = sum.z / samples;
    return ESP_OK;
}

esp_err_t mpu_read_accel(mpu_t *mpu, mpu_axis3_t *accel)
{
    uint8_t buffer[6] = {0};
    uint8_t reg = ACCEL_XOUT_H;
    esp_err_t err = i2c_master_transmit_receive(mpu->hmpu, &reg, 1, buffer, 6, -1);
    if (err != ESP_OK)
    {
        return err;
    }
    float lsb_per_g = 0;
    switch (mpu->accel_range)
    {
    case MPU_ACCEL_2G:
        lsb_per_g = 16384.0;
        break;
    case MPU_ACCEL_4G:
        lsb_per_g = 8192.0;
        break;
    case MPU_ACCEL_8G:
        lsb_per_g = 4096.0;
        break;
    case MPU_ACCEL_16G:
        lsb_per_g = 2048.0;
        break;
    default:
        lsb_per_g = 16384.0; // rest value take us to MPU_ACCEL_2G
        break;
    }
    accel->x = (int16_t)((buffer[0] << 8) | buffer[1]) / lsb_per_g;
    accel->y = (int16_t)((buffer[2] << 8) | buffer[3]) / lsb_per_g;
    accel->z = (int16_t)((buffer[4] << 8) | buffer[5]) / lsb_per_g;
    return err;
}

esp_err_t mpu_read_gyro(mpu_t *mpu, mpu_axis3_t *gyro)
{
    uint8_t buffer[6] = {0};
    uint8_t reg = GYRO_XOUT_H;
    esp_err_t err = i2c_master_transmit_receive(mpu->hmpu, &reg, 1, buffer, 6, -1);
    if (err != ESP_OK)
    {
        return err;
    }
    float lsb_per_deg_s = 0;
    switch (mpu->gyro_range)
    {
    case MPU_GYRO_250DPS:
        lsb_per_deg_s = 131;
        break;
    case MPU_GYRO_500DPS:
        lsb_per_deg_s = 65.5;
        break;
    case MPU_GYRO_1000DPS:
        lsb_per_deg_s = 32.8;
        break;
    case MPU_GYRO_2000DPS:
        lsb_per_deg_s = 16.4;
        break;
    default:
        lsb_per_deg_s = 131; // rest value take us to MPU_GYRO_250DPS
        break;
    }
    gyro->x = ((int16_t)((buffer[0] << 8) | buffer[1]) / lsb_per_deg_s) - mpu->gyro_bias.x;
    gyro->y = ((int16_t)((buffer[2] << 8) | buffer[3]) / lsb_per_deg_s) - mpu->gyro_bias.y;
    gyro->z = ((int16_t)((buffer[4] << 8) | buffer[5]) / lsb_per_deg_s) - mpu->gyro_bias.z;

    return err;
}

typedef struct
{
    float angle;
    float bias;
    float rate;

    float P[2][2];
} kalman_t;

static kalman_t roll_kalman = {
    .P = {{0, 0}, {0, 0}}};

static kalman_t pitch_kalman = {
    .P = {{0, 0}, {0, 0}}};

static float kalman_update(kalman_t *k, float new_angle, float new_rate, float dt)
{
    // Predict
    k->rate = new_rate - k->bias;
    k->angle += dt * k->rate;

    // Update covariance matrix
    k->P[0][0] += dt * (dt * k->P[1][1] - k->P[0][1] - k->P[1][0] + Q_ANGLE);
    k->P[0][1] -= dt * k->P[1][1];
    k->P[1][0] -= dt * k->P[1][1];
    k->P[1][1] += Q_BIAS * dt;

    // Innovation
    float S = k->P[0][0] + R_MEASURE;

    // Kalman gain
    float K[2];
    K[0] = k->P[0][0] / S;
    K[1] = k->P[1][0] / S;

    // Error
    float y = new_angle - k->angle;

    // Update angle and bias
    k->angle += K[0] * y;
    k->bias += K[1] * y;

    // Update covariance
    float P00_temp = k->P[0][0];
    float P01_temp = k->P[0][1];

    k->P[0][0] -= K[0] * P00_temp;
    k->P[0][1] -= K[0] * P01_temp;
    k->P[1][0] -= K[1] * P00_temp;
    k->P[1][1] -= K[1] * P01_temp;

    return k->angle;
}

esp_err_t mpu_get_orientation(mpu_t *mpu, mpu_orientation_t *orientation, float dt, mpu_filter_t filter)
{
    mpu_axis3_t accel;
    mpu_axis3_t gyro;

    esp_err_t err;

    err = mpu_read_accel(mpu, &accel);
    if (err != ESP_OK)
        return err;

    err = mpu_read_gyro(mpu, &gyro);
    if (err != ESP_OK)
        return err;

    float accel_roll;
    float accel_pitch; 
    switch (filter)
    {
    case MPU_FILTER_NONE:
        orientation->roll += gyro.x * dt;
        orientation->pitch += gyro.y * dt;
        orientation->yaw += gyro.z * dt;
        break;
    case MPU_FILTER_COMPLEMENTARY:
        orientation->roll += gyro.x * dt;
        orientation->pitch += gyro.y * dt;
        orientation->yaw += gyro.z * dt;

        accel_roll = atan2f(accel.y, accel.z) * RAD_TO_DEG;
        accel_pitch = atan2f(-accel.x, sqrtf(accel.y * accel.y + accel.z * accel.z)) * RAD_TO_DEG;

        orientation->roll = ALPHA * orientation->roll + (1.0f - ALPHA) * accel_roll;
        orientation->pitch = ALPHA * orientation->pitch + (1.0f - ALPHA) * accel_pitch;
        break;
    case MPU_FILTER_KALMAN:
        accel_roll = atan2f(accel.y, accel.z) * RAD_TO_DEG;
        accel_pitch = atan2f(-accel.x, sqrtf(accel.y * accel.y + accel.z * accel.z)) * RAD_TO_DEG;

        orientation->roll = kalman_update(&roll_kalman, accel_roll, gyro.x, dt);
        orientation->pitch = kalman_update(&pitch_kalman, accel_pitch, gyro.y, dt);

        orientation->yaw += gyro.z * dt;

        break;
    }

    return ESP_OK;
}

