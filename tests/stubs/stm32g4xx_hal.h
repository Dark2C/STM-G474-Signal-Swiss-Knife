/* Native model only: not a substitute for STM32 HAL or electrical testing. */
#ifndef MODEL_HAL_H
#define MODEL_HAL_H
#include <stdint.h>
#include <stddef.h>
typedef struct { uint32_t MODER,PUPDR; } GPIO_TypeDef;
typedef struct { uint32_t CR,MCR,DHR12R1,SR; } DAC_TypeDef;
typedef struct { uint32_t CR1,CR2,PSC,ARR,EGR,SR,CNT; } TIM_TypeDef;
typedef struct { uint32_t CCR,CPAR,CMAR,CNDTR; } Channel_TypeDef;
typedef struct { uint32_t ISR,IFCR; } DMA_TypeDef;
static GPIO_TypeDef gpio;
static DAC_TypeDef dac;
static TIM_TypeDef tim;
static Channel_TypeDef dma_channel, mux_channel;
static DMA_TypeDef dma;
#define GPIOA (&gpio)
#define DAC1 (&dac)
#define TIM6 (&tim)
#define DMA1 (&dma)
#define DMA1_Channel2 (&dma_channel)
#define DMAMUX1_Channel1 (&mux_channel)
#define DMA1_Channel2_IRQn 1
#define DMA_REQUEST_DAC1_CHANNEL1 6u
#define DMA_ISR_HTIF2 (1u<<6)
#define DMA_ISR_TCIF2 (1u<<5)
#define DMA_ISR_TEIF2 (1u<<7)
#define DMA_IFCR_CGIF2 (1u<<4)
#define DAC_CR_EN1 (1u<<0)
#define DAC_CR_TEN1 (1u<<1)
#define DAC_CR_TSEL1_0 (1u<<2)
#define DAC_CR_TSEL1_1 (1u<<3)
#define DAC_CR_TSEL1_2 (1u<<4)
#define DAC_CR_DMAEN1 (1u<<5)
#define DAC_SR_DMAUDR1 (1u<<6)
#define DAC_MCR_HFSEL_1 (1u<<7)
#define TIM_EGR_UG 1u
#define TIM_CR2_MMS_1 2u
#define TIM_CR1_CEN 1u
#define DMA_CCR_EN (1u<<0)
#define DMA_CCR_TCIE (1u<<1)
#define DMA_CCR_HTIE (1u<<2)
#define DMA_CCR_TEIE (1u<<3)
#define DMA_CCR_DIR (1u<<4)
#define DMA_CCR_CIRC (1u<<5)
#define DMA_CCR_MINC (1u<<6)
#define DMA_CCR_PSIZE_0 (1u<<8)
#define DMA_CCR_PSIZE_1 (1u<<9)
#define DMA_CCR_MSIZE_0 (1u<<10)
#define DMA_CCR_PL_1 (1u<<13)
#define __HAL_RCC_GPIOA_CLK_ENABLE() ((void)0)
#define __HAL_RCC_DAC1_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM6_CLK_ENABLE() ((void)0)
#define __HAL_RCC_DMA1_CLK_ENABLE() ((void)0)
#define __HAL_RCC_DMAMUX1_CLK_ENABLE() ((void)0)
#define __get_PRIMASK() (0u)
#define __disable_irq() ((void)0)
#define __set_PRIMASK(x) ((void)(x))
#define __DMB() ((void)0)
#define HAL_Delay(x) ((void)(x))
#define HAL_NVIC_SetPriority(a,b,c) ((void)(a),(void)(b),(void)(c))
#define HAL_NVIC_EnableIRQ(a) ((void)(a))
#define NVIC_ClearPendingIRQ(a) ((void)(a))
#endif
