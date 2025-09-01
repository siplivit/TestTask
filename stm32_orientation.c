#include "main.h"
#include <math.h>
#include <string.h>
#include <stdint.h>

extern I2C_HandleTypeDef hi2c1;
extern UART_HandleTypeDef huart2;

/* MPU-6050 */
#define MPU_ADDR         (0x68 << 1)
#define REG_PWR_MGMT_1   0x6B
#define REG_ACCEL_XOUT_H 0x3B

/* Protocol service bytes */
#define START_BYTE 0xA5
#define END_BYTE   0x5A
#define MSGID_ORI  0x01

static inline uint16_t crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) {
            if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
            else              crc <<= 1;
        }
    }
    return crc;
}

static HAL_StatusTypeDef mpu6050_init(void) {
    uint8_t v = 0x00;
    return HAL_I2C_Mem_Write(&hi2c1, MPU_ADDR, REG_PWR_MGMT_1, I2C_MEMADD_SIZE_8BIT, &v, 1, 10);
}

static HAL_StatusTypeDef mpu6050_read_raw(int16_t *ax, int16_t *ay, int16_t *az,
                                          int16_t *gx, int16_t *gy, int16_t *gz) {
    uint8_t buf[14];
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, REG_ACCEL_XOUT_H,
                                            I2C_MEMADD_SIZE_8BIT, buf, sizeof(buf), 10);
    if (st != HAL_OK) return st;
    *ax = (int16_t)((buf[0] << 8)  | buf[1]);
    *ay = (int16_t)((buf[2] << 8)  | buf[3]);
    *az = (int16_t)((buf[4] << 8)  | buf[5]);
    *gx = (int16_t)((buf[8] << 8)  | buf[9]);
    *gy = (int16_t)((buf[10] << 8) | buf[11]);
    *gz = (int16_t)((buf[12] << 8) | buf[13]);
    return HAL_OK;
}

/* Send frame with orientation (millidegress) */
static void send_orientation_packet(uint8_t seq, uint32_t ts_us,
                                    int32_t roll_md, int32_t pitch_md, int32_t yaw_md) {
    uint8_t payload[16];
    // timestamp_us (LE)
    payload[0] = (uint8_t)(ts_us);
    payload[1] = (uint8_t)(ts_us >> 8);
    payload[2] = (uint8_t)(ts_us >> 16);
    payload[3] = (uint8_t)(ts_us >> 24);
    // roll/pitch/yaw (LE)
    int32_t vals[3] = {roll_md, pitch_md, yaw_md};
    for (int i = 0; i < 3; ++i) {
        uint32_t v = (uint32_t)vals[i];
        payload[4 + i*4 + 0] = (uint8_t)(v);
        payload[4 + i*4 + 1] = (uint8_t)(v >> 8);
        payload[4 + i*4 + 2] = (uint8_t)(v >> 16);
        payload[4 + i*4 + 3] = (uint8_t)(v >> 24);
    }

    uint8_t header[3] = {MSGID_ORI, seq, (uint8_t)sizeof(payload)};
    uint16_t crc = crc16_ccitt(header, sizeof(header));
    crc = crc16_ccitt(payload, sizeof(payload)) ^ (crc ^ 0x0000);

    uint8_t frame[1 + 3 + 16 + 2 + 1];
    size_t off = 0;
    frame[off++] = START_BYTE;
    memcpy(&frame[off], header, sizeof(header)); off += sizeof(header);
    memcpy(&frame[off], payload, sizeof(payload)); off += sizeof(payload);
    frame[off++] = (uint8_t)(crc);    // CRC16 LE
    frame[off++] = (uint8_t)(crc >> 8);
    frame[off++] = END_BYTE;

    (void)HAL_UART_Transmit(&huart2, frame, off, 10);
}

void App_MainLoop(void) {
    (void)mpu6050_init();

    float roll = 0.0f, pitch = 0.0f, yaw = 0.0f;

    // Complimentary filter coeff (usually 0.95…0.99)
    // The closer to 1 → more trust in the gyroscope (it reacts quickly, but drifts).
    // The closer to 0 → more trust in the accelerometer (no drift, but noisy).
    // Complimentary filter gives acceptable roll/pitch for demo
    // but for production - take it out to a full-fledged filter (Mahony/Madgwick) and add a magnetometer for yaw
    const float alpha = 0.98f;

    uint32_t t_prev_ms = HAL_GetTick();
    uint8_t seq = 0;

    while (1) {
        int16_t ax, ay, az, gx, gy, gz;
        if (mpu6050_read_raw(&ax,&ay,&az,&gx,&gy,&gz) == HAL_OK) {
            uint32_t t_ms = HAL_GetTick();
            float dt = (t_ms - t_prev_ms) * 0.001f;
            t_prev_ms = t_ms;

            // Casting: 16384 LSB/g, 131 LSB/(°/s) — default scales MPU-6050
            // Acceleration in g units
            float ax_g = ax / 16384.0f;
            float ay_g = ay / 16384.0f;
            float az_g = az / 16384.0f;
            // Angular velocity in degrees/second
            float gx_dps = gx / 131.0f;
            float gy_dps = gy / 131.0f;
            float gz_dps = gz / 131.0f;

            // 57.2957795f → conversion factor from radians to degrees (180/π)
            float roll_acc  = atan2f(ay_g, az_g) * 57.2957795f;
            float pitch_acc = atan2f(-ax_g, sqrtf(ay_g*ay_g + az_g*az_g)) * 57.2957795f;

            roll  = alpha*(roll  + gx_dps*dt) + (1.0f-alpha)*roll_acc;
            pitch = alpha*(pitch + gy_dps*dt) + (1.0f-alpha)*pitch_acc;
            yaw   = yaw + gz_dps*dt;
            if (yaw > 180.0f) yaw -= 360.0f;
            if (yaw < -180.0f) yaw += 360.0f;

            int32_t roll_md  = (int32_t)(roll  * 1000.0f);
            int32_t pitch_md = (int32_t)(pitch * 1000.0f);
            int32_t yaw_md   = (int32_t)(yaw   * 1000.0f);

            send_orientation_packet(seq++, t_ms * 1000u, roll_md, pitch_md, yaw_md);
        }
        HAL_Delay(5); // delay ~5 ms → polling frequency ≈ 200 Hz
    }
}

/* Initialize I2C1 (400 kHz, 7-bit addresses) */
void MX_I2C1_Init(void)
{
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
}