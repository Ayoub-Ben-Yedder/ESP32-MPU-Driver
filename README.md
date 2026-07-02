# ESP32-MPU-DRIVER

A simple MPU driver for ESP32 using ESP-IDF I2C.

## Features

* Accelerometer and gyroscope reading
* Gyroscope calibration
* Roll, pitch, and yaw estimation
* Complementary and Kalman filters
* Configurable accel/gyro ranges

## Example

```c
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "mpu.h"

#define I2C_SDA_PIN 21
#define I2C_SCL_PIN 22
#define I2C_PORT I2C_NUM_0
#define I2C_FREQ_HZ 100000
#define MPU_ADDR 0x68

static i2c_master_bus_handle_t bus_handle;
static i2c_master_dev_handle_t mpu_handle;

void app_main(void)
{

    // Configure I2C bus
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_PORT,
        .sda_io_num = I2C_SDA_PIN,
        .scl_io_num = I2C_SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus_handle));

    // Add MPU device
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU_ADDR,
        .scl_speed_hz = I2C_FREQ_HZ,
    };

    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_cfg, &mpu_handle));

    mpu_t mpu = {
        .hmpu = mpu_handle,
        .accel_range = MPU_ACCEL_2G,
        .gyro_range = MPU_GYRO_250DPS,
        .gyro_bias = {0},
    };

    ESP_ERROR_CHECK(mpu_init(&mpu));
    ESP_ERROR_CHECK(mpu_calibrate(&mpu, 500));

    mpu_orientation_t orientation = {0};
    while (1)
    {
        ESP_ERROR_CHECK(
            mpu_get_orientation(&mpu, &orientation, 0.01f, MPU_FILTER_KALMAN)
        );

        printf(
            "Roll: %.2f Pitch: %.2f Yaw: %.2f\n",
            orientation.roll,
            orientation.pitch,
            orientation.yaw
        );

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
```

## Filter Tuning

The filter parameters can be adjusted in `mpu.h` to match your application.

```c
// Complementary filter
#define ALPHA 0.98f

// Kalman filter
#define Q_ANGLE     0.001f
#define Q_BIAS      0.003f
#define R_MEASURE   0.03f
```

Increase ALPHA for more gyro influence in the complementary filter.
Decrease ALPHA for more accelerometer correction.
Adjust Q_ANGLE, Q_BIAS, and R_MEASURE to tune the Kalman filter response.

Different sensors and applications may require different values for the best stability and responsiveness.