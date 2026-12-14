#ifndef CAU_HINH_IMU_H
#define CAU_HINH_IMU_H
/* CAU_HOI: confirm wiring. Default disabled: no touching unconfirmed pins. */
#ifndef CO_IMU
#define CO_IMU 0
#endif
#define IMU_I2C I2C1
#define IMU_GPIO GPIOB
#define IMU_SCL GPIO_PIN_8
#define IMU_SDA GPIO_PIN_9
#define IMU_GPIO_AF GPIO_AF4_I2C1
#define IMU_ADDR_7BIT 0x69u
/* HSI64 kernel, ~400kHz assumed external pullups, verify rise/fall on board. */
#define IMU_I2C_TIMING 0x1090202Bu
#define IMU_SCALE_G (1.0f/16384.0f)
#define IMU_SCALE_DPS (1.0f/131.0f)
#endif
