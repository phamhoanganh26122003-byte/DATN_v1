#ifndef ICM20602_ASYNC_H
#define ICM20602_ASYNC_H
#include "cau_hinh_imu.h"
typedef struct { int16_t acc[3],gyro[3];uint32_t t_us,read_cycles,errors;uint8_t ok; } imu_sample_t;
static volatile imu_sample_t imu_sample;
#if CO_IMU
static I2C_HandleTypeDef imu_i2c;
static uint8_t imu_bytes[14];
static volatile uint8_t imu_busy;
static uint32_t imu_begin,imu_last_ms;
static int imu_write(uint8_t reg,uint8_t val){return HAL_I2C_Mem_Write(&imu_i2c,IMU_ADDR_7BIT<<1,reg,I2C_MEMADD_SIZE_8BIT,&val,1,2)==HAL_OK;}
static void imu_init(void){
 RCC_PeriphCLKInitTypeDef clk={0};clk.PeriphClockSelection=RCC_PERIPHCLK_I2C1;clk.I2c123ClockSelection=RCC_I2C123CLKSOURCE_HSI;
 if(HAL_RCCEx_PeriphCLKConfig(&clk)!=HAL_OK)return;
 __HAL_RCC_GPIOB_CLK_ENABLE();__HAL_RCC_I2C1_CLK_ENABLE();
 GPIO_InitTypeDef g={0};g.Pin=IMU_SCL|IMU_SDA;g.Mode=GPIO_MODE_AF_OD;g.Pull=GPIO_PULLUP;g.Speed=GPIO_SPEED_FREQ_VERY_HIGH;g.Alternate=IMU_GPIO_AF;HAL_GPIO_Init(IMU_GPIO,&g);
 imu_i2c.Instance=IMU_I2C;imu_i2c.Init.Timing=IMU_I2C_TIMING;imu_i2c.Init.AddressingMode=I2C_ADDRESSINGMODE_7BIT;
 if(HAL_I2C_Init(&imu_i2c)!=HAL_OK)return;
 HAL_NVIC_SetPriority(I2C1_EV_IRQn,7,0);HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);HAL_NVIC_SetPriority(I2C1_ER_IRQn,7,0);HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
 uint8_t who=0;
 if(HAL_I2C_Mem_Read(&imu_i2c,IMU_ADDR_7BIT<<1,0x75,I2C_MEMADD_SIZE_8BIT,&who,1,2)!=HAL_OK || who!=0x12u){imu_sample.errors++;return;}
 if(!imu_write(0x6b,0x80)){return;}
 HAL_Delay(100);
 if(!imu_write(0x6b,1)||!imu_write(0x6c,0)||!imu_write(0x1a,1)||!imu_write(0x19,0)||!imu_write(0x1b,0)||!imu_write(0x1c,0)||!imu_write(0x1d,2)){imu_sample.errors++;return;}
 imu_last_ms=HAL_GetTick();
}
void I2C1_EV_IRQHandler(void){HAL_I2C_EV_IRQHandler(&imu_i2c);}
void I2C1_ER_IRQHandler(void){HAL_I2C_ER_IRQHandler(&imu_i2c);}
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef*h){
 if(h!=&imu_i2c)return;
 imu_sample.ok=0;__DMB();
 for(unsigned j=0;j<3;j++){imu_sample.acc[j]=(int16_t)((uint16_t)imu_bytes[2*j]<<8|imu_bytes[2*j+1]);imu_sample.gyro[j]=(int16_t)((uint16_t)imu_bytes[8+2*j]<<8|imu_bytes[9+2*j]);}
 imu_sample.read_cycles=DWT->CYCCNT-imu_begin;imu_sample.t_us=HAL_GetTick()*1000u;__DMB();imu_sample.ok=1;imu_busy=0;
}
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef*h){if(h==&imu_i2c){imu_sample.ok=0;imu_sample.errors++;imu_busy=0;}}
/* MAIN LOOP ONLY. No blocking I2C calls, polling or wait in TIM6. */
static void imu_poll(void){
 uint32_t now=HAL_GetTick();if(imu_sample.ok && (uint32_t)(now*1000u-imu_sample.t_us)>10000u)imu_sample.ok=0;
 if(imu_busy){if((uint32_t)(now-imu_last_ms)>3u){imu_sample.ok=0;imu_sample.errors++;/* Abort in main context; TIM6 remains enabled. */HAL_I2C_DeInit(&imu_i2c);HAL_I2C_Init(&imu_i2c);imu_busy=0;}return;}
 if((uint32_t)(now-imu_last_ms)<1u){return;}
 imu_last_ms=now;imu_begin=DWT->CYCCNT;imu_busy=1;
 if(HAL_I2C_Mem_Read_IT(&imu_i2c,IMU_ADDR_7BIT<<1,0x3b,I2C_MEMADD_SIZE_8BIT,imu_bytes,14)!=HAL_OK){imu_busy=0;imu_sample.ok=0;imu_sample.errors++;}
}
#else
static void imu_init(void){}
static void imu_poll(void){}
#endif
#endif
