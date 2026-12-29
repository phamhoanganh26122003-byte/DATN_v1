#pragma once
/* HAL gia de chay main.c THAT tren may tinh: thanh ghi la bo nho mmap tai dung dia chi STM32H723. */
#include <stdint.h>
#include <string.h>
#include <stdbool.h>
#define __CORE_CM7_H_GENERIC
#define __CORE_CM7_H_DEPENDANT
#define __I volatile const
#define __O volatile
#define __IO volatile
#define __IM volatile const
#define __OM volatile
#define __IOM volatile
#define __STATIC_INLINE static inline
#define __STATIC_FORCEINLINE static inline
#define __SYSTEM_STM32H7XX_H
#define STM32H723xx
#include "stm32h723xx.h"
static inline void __disable_irq(void){ __asm__ volatile("":::"memory"); }
static inline void __enable_irq(void){ __asm__ volatile("":::"memory"); }
static inline void __DMB(void){ __asm__ volatile("":::"memory"); }
static inline void __DSB(void){ __asm__ volatile("":::"memory"); }
static inline void __ISB(void){ __asm__ volatile("":::"memory"); }
static inline uint32_t __get_PRIMASK(void){ return 0u; }
static inline void __set_PRIMASK(uint32_t x){ (void)x; }
static inline void __NOP(void){}
extern volatile uint32_t uwTick;
uint32_t HAL_GetTick(void);
