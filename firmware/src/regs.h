// ============================================================================
// STM32F429ZGT6 minimal register definitions (bare-metal, no HAL)
// ----------------------------------------------------------------------------
// Only the peripherals used by this firmware are defined. The layout follows
// RM0090. This file deliberately avoids vendor headers so the firmware can be
// built with a plain arm-none-eabi-gcc installation.
// ============================================================================
#ifndef STM32F429_REGS_H
#define STM32F429_REGS_H

#include <stdint.h>

#define __IO volatile
#define __I  volatile const
#define __O  volatile

// ---------------------------------------------------------------------------
// Core peripherals
// ---------------------------------------------------------------------------
#define SCS_BASE        0xE000E000u
#define SCB_BASE        0xE000ED00u
#define NVIC_BASE       0xE000E100u
#define SYSTICK_BASE    0xE000E010u
#define DWT_BASE        0xE0001000u

#define SCB_CPACR       (*(__IO uint32_t *)(SCB_BASE + 0x88))
#define SCB_ICSR        (*(__IO uint32_t *)(SCB_BASE + 0x04))
#define SCB_VTOR        (*(__IO uint32_t *)(SCB_BASE + 0x08))
#define SCB_SCR         (*(__IO uint32_t *)(SCB_BASE + 0x10))
#define SCB_SHPR3       (*(__IO uint32_t *)(SCB_BASE + 0x20))

#define NVIC_ISER(n)    (*(__IO uint32_t *)(NVIC_BASE + 0x000 + 4u * (n)))
#define NVIC_ICER(n)    (*(__IO uint32_t *)(NVIC_BASE + 0x080 + 4u * (n)))
#define NVIC_ISPR(n)    (*(__IO uint32_t *)(NVIC_BASE + 0x100 + 4u * (n)))
#define NVIC_ICPR(n)    (*(__IO uint32_t *)(NVIC_BASE + 0x180 + 4u * (n)))
#define NVIC_IPR(n)     (*(__IO uint8_t  *)(NVIC_BASE + 0x300 + (n)))

#define SYST_CSR        (*(__IO uint32_t *)(SYSTICK_BASE + 0x00))
#define SYST_RVR        (*(__IO uint32_t *)(SYSTICK_BASE + 0x04))
#define SYST_CVR        (*(__IO uint32_t *)(SYSTICK_BASE + 0x08))
#define SYST_CALIB      (*(__I  uint32_t *)(SYSTICK_BASE + 0x0C))

#define DWT_CTRL        (*(__IO uint32_t *)(DWT_BASE + 0x00))
#define DWT_CYCCNT      (*(__IO uint32_t *)(DWT_BASE + 0x04))
#define DEMCR           (*(__IO uint32_t *)(0xE000EDFCu))
#define CoreDebug_DEMCR_TRCENA  (1u << 24)

// ---------------------------------------------------------------------------
// Clock / power
// ---------------------------------------------------------------------------
#define RCC_BASE        0x40023800u
#define RCC_CR          (*(__IO uint32_t *)(RCC_BASE + 0x00))
#define RCC_PLLCFGR     (*(__IO uint32_t *)(RCC_BASE + 0x04))
#define RCC_CFGR        (*(__IO uint32_t *)(RCC_BASE + 0x08))
#define RCC_CIR         (*(__IO uint32_t *)(RCC_BASE + 0x0C))
#define RCC_AHB1RSTR    (*(__IO uint32_t *)(RCC_BASE + 0x10))
#define RCC_AHB2RSTR    (*(__IO uint32_t *)(RCC_BASE + 0x14))
#define RCC_AHB3RSTR    (*(__IO uint32_t *)(RCC_BASE + 0x18))
#define RCC_APB1RSTR    (*(__IO uint32_t *)(RCC_BASE + 0x20))
#define RCC_APB2RSTR    (*(__IO uint32_t *)(RCC_BASE + 0x24))
#define RCC_AHB1ENR     (*(__IO uint32_t *)(RCC_BASE + 0x30))
#define RCC_AHB2ENR     (*(__IO uint32_t *)(RCC_BASE + 0x34))
#define RCC_AHB3ENR     (*(__IO uint32_t *)(RCC_BASE + 0x38))
#define RCC_APB1ENR     (*(__IO uint32_t *)(RCC_BASE + 0x40))
#define RCC_APB2ENR     (*(__IO uint32_t *)(RCC_BASE + 0x44))
#define RCC_AHB1LPENR   (*(__IO uint32_t *)(RCC_BASE + 0x50))
#define RCC_AHB2LPENR   (*(__IO uint32_t *)(RCC_BASE + 0x54))
#define RCC_AHB3LPENR   (*(__IO uint32_t *)(RCC_BASE + 0x58))
#define RCC_APB1LPENR   (*(__IO uint32_t *)(RCC_BASE + 0x60))
#define RCC_APB2LPENR   (*(__IO uint32_t *)(RCC_BASE + 0x64))
#define RCC_BDCR        (*(__IO uint32_t *)(RCC_BASE + 0x70))
#define RCC_CSR         (*(__IO uint32_t *)(RCC_BASE + 0x74))
#define RCC_CSR_RMVF      (1u << 24)
#define RCC_CSR_BORRSTF   (1u << 25)
#define RCC_CSR_PINRSTF   (1u << 26)
#define RCC_CSR_PORRSTF   (1u << 27)
#define RCC_CSR_SFTRSTF   (1u << 28)
#define RCC_CSR_IWDGRSTF  (1u << 29)
#define RCC_CSR_WWDGRSTF  (1u << 30)
#define RCC_CSR_LPWRRSTF  (1u << 31)
#define RCC_SSCGR       (*(__IO uint32_t *)(RCC_BASE + 0x80))
#define RCC_PLLI2SCFGR  (*(__IO uint32_t *)(RCC_BASE + 0x84))
#define RCC_PLLSAICFGR  (*(__IO uint32_t *)(RCC_BASE + 0x88))
#define RCC_DCKCFGR     (*(__IO uint32_t *)(RCC_BASE + 0x8C))

#define RCC_CR_HSION        (1u << 0)
#define RCC_CR_HSIRDY       (1u << 1)
#define RCC_CR_HSEON        (1u << 16)
#define RCC_CR_HSERDY       (1u << 17)
#define RCC_CR_HSEBYP       (1u << 18)
#define RCC_CR_CSSON        (1u << 19)
#define RCC_CR_PLLON        (1u << 24)
#define RCC_CR_PLLRDY       (1u << 25)
#define RCC_CR_PLLI2SON     (1u << 26)
#define RCC_CR_PLLI2SRDY    (1u << 27)

#define RCC_CFGR_SW_HSI     (0u << 0)
#define RCC_CFGR_SW_HSE     (1u << 0)
#define RCC_CFGR_SW_PLL     (2u << 0)
#define RCC_CFGR_SWS_MASK   (3u << 2)
#define RCC_CFGR_SWS_PLL    (2u << 2)
#define RCC_CFGR_HPRE_DIV1  (0u << 4)
#define RCC_CFGR_PPRE1_DIV4 (5u << 10)
#define RCC_CFGR_PPRE1_DIV8 (6u << 10)
#define RCC_CFGR_PPRE2_DIV2 (4u << 13)
#define RCC_CFGR_PPRE2_DIV4 (5u << 13)

#define RCC_AHB1ENR_GPIOAEN (1u << 0)
#define RCC_AHB1ENR_GPIOBEN (1u << 1)
#define RCC_AHB1ENR_GPIOCEN (1u << 2)
#define RCC_AHB1ENR_GPIODEN (1u << 3)
#define RCC_AHB1ENR_GPIOEEN (1u << 4)
#define RCC_AHB1ENR_GPIOFEN (1u << 5)
#define RCC_AHB1ENR_GPIOGEN (1u << 6)
#define RCC_AHB1ENR_GPIOHEN (1u << 7)
#define RCC_AHB1ENR_CCMDATARAMEN (1u << 20)
#define RCC_AHB1ENR_DMA1EN  (1u << 21)
#define RCC_AHB1ENR_DMA2EN  (1u << 22)
#define RCC_AHB1ENR_ETHMACEN (1u << 25)
#define RCC_AHB1ENR_OTGHSEN (1u << 29)
#define RCC_AHB1ENR_OTGHSULPIEN (1u << 30)

#define RCC_AHB2ENR_OTGFSEN (1u << 7)
#define RCC_AHB3ENR_FMCEN   (1u << 0)

#define RCC_APB1ENR_TIM2EN   (1u << 0)
#define RCC_APB1ENR_TIM3EN   (1u << 1)
#define RCC_APB1ENR_TIM4EN   (1u << 2)
#define RCC_APB1ENR_TIM5EN   (1u << 3)
#define RCC_APB1ENR_TIM6EN   (1u << 4)
#define RCC_APB1ENR_TIM7EN   (1u << 5)
#define RCC_APB1ENR_TIM12EN  (1u << 6)
#define RCC_APB1ENR_TIM13EN  (1u << 7)
#define RCC_APB1ENR_TIM14EN  (1u << 8)
#define RCC_APB1ENR_WWDGEN   (1u << 11)
#define RCC_APB1ENR_SPI2EN   (1u << 14)
#define RCC_APB1ENR_SPI3EN   (1u << 15)
#define RCC_APB1ENR_USART2EN (1u << 17)
#define RCC_APB1ENR_USART3EN (1u << 18)
#define RCC_APB1ENR_UART4EN  (1u << 19)
#define RCC_APB1ENR_UART5EN  (1u << 20)
#define RCC_APB1ENR_I2C1EN   (1u << 21)
#define RCC_APB1ENR_I2C2EN   (1u << 22)
#define RCC_APB1ENR_I2C3EN   (1u << 23)
#define RCC_APB1ENR_CAN1EN   (1u << 25)
#define RCC_APB1ENR_CAN2EN   (1u << 26)
#define RCC_APB1ENR_PWREN    (1u << 28)
#define RCC_APB1ENR_DACEN    (1u << 29)

#define RCC_APB2ENR_TIM1EN   (1u << 0)
#define RCC_APB2ENR_TIM8EN   (1u << 1)
#define RCC_APB2ENR_USART1EN (1u << 4)
#define RCC_APB2ENR_USART6EN (1u << 5)
#define RCC_APB2ENR_ADC1EN   (1u << 8)
#define RCC_APB2ENR_ADC2EN   (1u << 9)
#define RCC_APB2ENR_ADC3EN   (1u << 10)
#define RCC_APB2ENR_SDIOEN   (1u << 11)
#define RCC_APB2ENR_SPI1EN   (1u << 12)
#define RCC_APB2ENR_SYSCFGEN (1u << 14)
#define RCC_APB2ENR_TIM9EN   (1u << 16)
#define RCC_APB2ENR_TIM10EN  (1u << 17)
#define RCC_APB2ENR_TIM11EN  (1u << 18)
#define RCC_APB2ENR_LTDCEN   (1u << 26)

#define RCC_BDCR_LSEON      (1u << 0)
#define RCC_BDCR_LSERDY     (1u << 1)
#define RCC_BDCR_RTCSEL_LSE (1u << 8)
#define RCC_BDCR_RTCEN      (1u << 15)
#define RCC_BDCR_BDRST      (1u << 16)

#define FLASH_R_BASE    0x40023C00u
#define FLASH_ACR       (*(__IO uint32_t *)(FLASH_R_BASE + 0x00))
#define FLASH_ACR_LATENCY_5WS (5u << 0)
#define FLASH_ACR_LATENCY_6WS (6u << 0)
#define FLASH_ACR_PRFTEN      (1u << 8)
#define FLASH_ACR_ICEN        (1u << 9)
#define FLASH_ACR_DCEN        (1u << 10)

#define PWR_BASE        0x40007000u
#define PWR_CR          (*(__IO uint32_t *)(PWR_BASE + 0x00))
#define PWR_CSR         (*(__IO uint32_t *)(PWR_BASE + 0x04))
#define PWR_CR_LPDS     (1u << 0)
#define PWR_CR_PDDS     (1u << 1)
#define PWR_CR_CWUF     (1u << 2)
#define PWR_CR_CSBF     (1u << 3)
#define PWR_CR_PVDE     (1u << 4)
#define PWR_CR_DBP      (1u << 8)
#define PWR_CR_FPDS     (1u << 9)
#define PWR_CR_VOS      (1u << 14)
#define PWR_CR_VOS_MASK (3u << 14)
#define PWR_CR_VOS_SCALE1 (3u << 14)
#define PWR_CR_ODEN     (1u << 16)
#define PWR_CR_ODSWEN   (1u << 17)
#define PWR_CSR_WUF     (1u << 0)
#define PWR_CSR_SBF     (1u << 1)
#define PWR_CSR_PVDO    (1u << 2)
#define PWR_CSR_BRR     (1u << 3)
#define PWR_CSR_VOSRDY  (1u << 14)
#define PWR_CSR_ODRDY   (1u << 16)
#define PWR_CSR_ODSWRDY (1u << 17)

// ---------------------------------------------------------------------------
// GPIO
// ---------------------------------------------------------------------------
typedef struct {
    __IO uint32_t MODER;
    __IO uint32_t OTYPER;
    __IO uint32_t OSPEEDR;
    __IO uint32_t PUPDR;
    __IO uint32_t IDR;
    __IO uint32_t ODR;
    __IO uint32_t BSRR;
    __IO uint32_t LCKR;
    __IO uint32_t AFR[2];
} GPIO_TypeDef;

#define GPIOA_BASE 0x40020000u
#define GPIOB_BASE 0x40020400u
#define GPIOC_BASE 0x40020800u
#define GPIOD_BASE 0x40020C00u
#define GPIOE_BASE 0x40021000u
#define GPIOF_BASE 0x40021400u
#define GPIOG_BASE 0x40021800u
#define GPIOH_BASE 0x40021C00u

#define GPIOA ((GPIO_TypeDef *)GPIOA_BASE)
#define GPIOB ((GPIO_TypeDef *)GPIOB_BASE)
#define GPIOC ((GPIO_TypeDef *)GPIOC_BASE)
#define GPIOD ((GPIO_TypeDef *)GPIOD_BASE)
#define GPIOE ((GPIO_TypeDef *)GPIOE_BASE)
#define GPIOF ((GPIO_TypeDef *)GPIOF_BASE)
#define GPIOG ((GPIO_TypeDef *)GPIOG_BASE)
#define GPIOH ((GPIO_TypeDef *)GPIOH_BASE)

#define GPIO_MODE_INPUT   0u
#define GPIO_MODE_OUTPUT  1u
#define GPIO_MODE_AF      2u
#define GPIO_MODE_ANALOG  3u

#define GPIO_PULL_NONE    0u
#define GPIO_PULL_UP      1u
#define GPIO_PULL_DOWN    2u

// ---------------------------------------------------------------------------
// USART
// ---------------------------------------------------------------------------
typedef struct {
    __IO uint32_t SR;
    __IO uint32_t DR;
    __IO uint32_t BRR;
    __IO uint32_t CR1;
    __IO uint32_t CR2;
    __IO uint32_t CR3;
    __IO uint32_t GTPR;
} USART_TypeDef;

#define USART1_BASE 0x40011000u
#define USART2_BASE 0x40004400u
#define USART3_BASE 0x40004800u
#define UART4_BASE  0x40004C00u
#define UART5_BASE  0x40005000u
#define USART6_BASE 0x40011400u

#define USART1 ((USART_TypeDef *)USART1_BASE)
#define USART2 ((USART_TypeDef *)USART2_BASE)
#define USART3 ((USART_TypeDef *)USART3_BASE)
#define USART6 ((USART_TypeDef *)USART6_BASE)

#define USART_SR_PE   (1u << 0)
#define USART_SR_FE   (1u << 1)
#define USART_SR_NF   (1u << 2)
#define USART_SR_ORE  (1u << 3)
#define USART_SR_IDLE (1u << 4)
#define USART_SR_RXNE (1u << 5)
#define USART_SR_TC   (1u << 6)
#define USART_SR_TXE  (1u << 7)
#define USART_CR1_RE  (1u << 2)
#define USART_CR1_TE  (1u << 3)
#define USART_CR1_RXNEIE (1u << 5)
#define USART_CR1_TCIE   (1u << 6)
#define USART_CR1_TXEIE  (1u << 7)
#define USART_CR1_UE     (1u << 13)

// ---------------------------------------------------------------------------
// Timers
// ---------------------------------------------------------------------------
typedef struct {
    __IO uint32_t CR1;
    __IO uint32_t CR2;
    __IO uint32_t SMCR;
    __IO uint32_t DIER;
    __IO uint32_t SR;
    __IO uint32_t EGR;
    __IO uint32_t CCMR1;
    __IO uint32_t CCMR2;
    __IO uint32_t CCER;
    __IO uint32_t CNT;
    __IO uint32_t PSC;
    __IO uint32_t ARR;
    __IO uint32_t RCR;
    __IO uint32_t CCR1;
    __IO uint32_t CCR2;
    __IO uint32_t CCR3;
    __IO uint32_t CCR4;
    __IO uint32_t BDTR;
    __IO uint32_t DCR;
    __IO uint32_t DMAR;
    __IO uint32_t OR;
} TIM_TypeDef;

#define TIM1_BASE 0x40010000u
#define TIM2_BASE 0x40000000u
#define TIM3_BASE 0x40000400u
#define TIM4_BASE 0x40000800u
#define TIM5_BASE 0x40000C00u
#define TIM6_BASE 0x40001000u
#define TIM7_BASE 0x40001400u
#define TIM8_BASE 0x40010400u
#define TIM9_BASE 0x40014000u
#define TIM10_BASE 0x40014400u
#define TIM11_BASE 0x40014800u
#define TIM12_BASE 0x40001800u

#define TIM1  ((TIM_TypeDef *)TIM1_BASE)
#define TIM2  ((TIM_TypeDef *)TIM2_BASE)
#define TIM3  ((TIM_TypeDef *)TIM3_BASE)
#define TIM4  ((TIM_TypeDef *)TIM4_BASE)
#define TIM6  ((TIM_TypeDef *)TIM6_BASE)
#define TIM7  ((TIM_TypeDef *)TIM7_BASE)

#define TIM_CR1_CEN     (1u << 0)
#define TIM_CR1_UDIS    (1u << 1)
#define TIM_CR1_URS     (1u << 2)
#define TIM_CR1_ARPE    (1u << 7)
#define TIM_CR2_MMS(x)  ((uint32_t)(x) << 4)
#define TIM_CR2_MMS_UPDATE (2u << 4)
#define TIM_DIER_UIE    (1u << 0)
#define TIM_DIER_UDE    (1u << 8)
#define TIM_SR_UIF      (1u << 0)
#define TIM_EGR_UG      (1u << 0)
#define TIM_CCMR1_OC1M_PWM1 (6u << 4)
#define TIM_CCMR1_OC2M_PWM1 (6u << 12)
#define TIM_CCMR1_OC2PE (1u << 11)
#define TIM_CCER_CC1E   (1u << 0)
#define TIM_CCER_CC2E   (1u << 4)

// ---------------------------------------------------------------------------
// DMA
// ---------------------------------------------------------------------------
typedef struct {
    __IO uint32_t CR;
    __IO uint32_t NDTR;
    __IO uint32_t PAR;
    __IO uint32_t M0AR;
    __IO uint32_t M1AR;
    __IO uint32_t FCR;
} DMA_Stream_TypeDef;

typedef struct {
    __IO uint32_t LISR;
    __IO uint32_t HISR;
    __IO uint32_t LIFCR;
    __IO uint32_t HIFCR;
    DMA_Stream_TypeDef S[8];
} DMA_TypeDef;

#define DMA1_BASE 0x40026000u
#define DMA2_BASE 0x40026400u
#define DMA1 ((DMA_TypeDef *)DMA1_BASE)
#define DMA2 ((DMA_TypeDef *)DMA2_BASE)

#define DMA_SxCR_EN         (1u << 0)
#define DMA_SxCR_DMEIE      (1u << 1)
#define DMA_SxCR_TEIE       (1u << 2)
#define DMA_SxCR_HTIE       (1u << 3)
#define DMA_SxCR_TCIE       (1u << 4)
#define DMA_SxCR_PFCTRL     (1u << 5)
#define DMA_SxCR_DIR_MEM2PER (1u << 6)
#define DMA_SxCR_DIR_MEM2MEM (2u << 6)
#define DMA_SxCR_CIRC       (1u << 8)
#define DMA_SxCR_PINC       (1u << 9)
#define DMA_SxCR_MINC       (1u << 10)
#define DMA_SxCR_PSIZE_16   (1u << 11)
#define DMA_SxCR_MSIZE_16   (1u << 13)
#define DMA_SxCR_PSIZE_32   (2u << 11)
#define DMA_SxCR_MSIZE_32   (2u << 13)
#define DMA_SxCR_PL_MEDIUM  (1u << 16)
#define DMA_SxCR_PL_HIGH    (2u << 16)
#define DMA_SxCR_PL_VHIGH   (3u << 16)
#define DMA_SxCR_CHSEL(x)   ((uint32_t)(x) << 25)

// Stream flag bits. The same positions are used in LISR/HISR (read) and
// LIFCR/HIFCR (write 1 to clear).
#define DMA_LISR_FEIF0      (1u << 0)
#define DMA_LISR_DMEIF0     (1u << 2)
#define DMA_LISR_TEIF0      (1u << 3)
#define DMA_LISR_HTIF0      (1u << 4)
#define DMA_LISR_TCIF0      (1u << 5)
#define DMA_LISR_FEIF3      (1u << 22)
#define DMA_LISR_DMEIF3     (1u << 24)
#define DMA_LISR_TEIF3      (1u << 25)
#define DMA_LISR_HTIF3      (1u << 26)
#define DMA_LISR_TCIF3      (1u << 27)
#define DMA_LISR_ERR3       (DMA_LISR_FEIF3 | DMA_LISR_DMEIF3 | DMA_LISR_TEIF3)
#define DMA_HISR_FEIF6      (1u << 16)
#define DMA_HISR_DMEIF6     (1u << 18)
#define DMA_HISR_TEIF6      (1u << 19)
#define DMA_HISR_HTIF6      (1u << 20)
#define DMA_HISR_TCIF6      (1u << 21)
#define DMA_HISR_ERR6       (DMA_HISR_FEIF6 | DMA_HISR_DMEIF6 | DMA_HISR_TEIF6)

// ---------------------------------------------------------------------------
// DAC / ADC
// ---------------------------------------------------------------------------
typedef struct {
    __IO uint32_t CR;
    __IO uint32_t SWTRIGR;
    __IO uint32_t DHR12R1;
    __IO uint32_t DHR12L1;
    __IO uint32_t DHR8R1;
    __IO uint32_t DHR12R2;
    __IO uint32_t DHR12L2;
    __IO uint32_t DHR8R2;
    __IO uint32_t DHR12RD;
    __IO uint32_t DHR12LD;
    __IO uint32_t DHR8RD;
    __IO uint32_t DOR1;
    __IO uint32_t DOR2;
    __IO uint32_t SR;
} DAC_TypeDef;

#define DAC_BASE 0x40007400u
#define DAC ((DAC_TypeDef *)DAC_BASE)

#define DAC_CR_EN1         (1u << 0)
#define DAC_CR_TEN1        (1u << 2)
#define DAC_CR_TSEL1(x)    ((uint32_t)(x) << 3)
#define DAC_CR_WAVE1(x)    ((uint32_t)(x) << 6)
#define DAC_CR_MAMP1(x)    ((uint32_t)(x) << 8)
#define DAC_CR_DMAEN1      (1u << 12)
#define DAC_CR_EN2         (1u << 16)
#define DAC_CR_TEN2        (1u << 18)
#define DAC_CR_TSEL2(x)    ((uint32_t)(x) << 19)
#define DAC_CR_DMAEN2      (1u << 28)
#define DAC_SR_DMAUDR1     (1u << 13)
#define DAC_SR_DMAUDR2     (1u << 29)
#define DAC_TSEL_TIM6_TRGO 0u
#define DAC_TSEL_TIM7_TRGO 5u

typedef struct {
    __IO uint32_t SR;
    __IO uint32_t CR1;
    __IO uint32_t CR2;
    __IO uint32_t SMPR1;
    __IO uint32_t SMPR2;
    __IO uint32_t JOFR1;
    __IO uint32_t JOFR2;
    __IO uint32_t JOFR3;
    __IO uint32_t JOFR4;
    __IO uint32_t HTR;
    __IO uint32_t LTR;
    __IO uint32_t SQR1;
    __IO uint32_t SQR2;
    __IO uint32_t SQR3;
    __IO uint32_t JSQR;
    __IO uint32_t JDR1;
    __IO uint32_t JDR2;
    __IO uint32_t JDR3;
    __IO uint32_t JDR4;
    __IO uint32_t DR;
} ADC_TypeDef;

#define ADC1_BASE 0x40012000u
#define ADC_COMMON_BASE 0x40012300u
#define ADC1 ((ADC_TypeDef *)ADC1_BASE)
#define ADC_CCR (*(__IO uint32_t *)(ADC_COMMON_BASE + 0x04))

#define ADC_CR1_SCAN       (1u << 8)
#define ADC_CR2_ADON       (1u << 0)
#define ADC_CR2_SWSTART    (1u << 30)
#define ADC_CR2_EXTEN(x)   ((uint32_t)(x) << 28)
#define ADC_SR_EOC         (1u << 1)
#define ADC_CCR_ADCPRE_DIV4 (1u << 16)
#define ADC_CCR_TSVREFE    (1u << 23)

// ---------------------------------------------------------------------------
// RTC
// ---------------------------------------------------------------------------
typedef struct {
    __IO uint32_t TR;
    __IO uint32_t DR;
    __IO uint32_t CR;
    __IO uint32_t ISR;
    __IO uint32_t PRER;
    __IO uint32_t WUTR;
    __IO uint32_t CALIBR;
    __IO uint32_t ALRMAR;
    __IO uint32_t ALRMBR;
    __IO uint32_t WPR;
    __IO uint32_t SSR;
    __IO uint32_t TAFCR;
    __IO uint32_t ALRMASSR;
    __IO uint32_t ALRMBSSR;
    uint32_t RESERVED;
    __IO uint32_t BKP0R;
} RTC_TypeDef;

#define RTC_BASE 0x40002800u
#define RTC ((RTC_TypeDef *)RTC_BASE)
#define RTC_ISR_INITF   (1u << 6)
#define RTC_ISR_RSF     (1u << 5)
#define RTC_ISR_INITS   (1u << 4)
#define RTC_TR_PM       (1u << 22)
#define RTC_CR_FMT      (1u << 6)
#define RTC_CR_BYPSHAD  (1u << 5)
#define RTC_WPR_KEY1    0xCAu
#define RTC_WPR_KEY2    0x53u

// ---------------------------------------------------------------------------
// I2C
// ---------------------------------------------------------------------------
typedef struct {
    __IO uint32_t CR1;
    __IO uint32_t CR2;
    __IO uint32_t OAR1;
    __IO uint32_t OAR2;
    __IO uint32_t DR;
    __IO uint32_t SR1;
    __IO uint32_t SR2;
    __IO uint32_t CCR;
    __IO uint32_t TRISE;
    __IO uint32_t FLTR;
} I2C_TypeDef;

#define I2C1_BASE 0x40005400u
#define I2C1 ((I2C_TypeDef *)I2C1_BASE)
#define I2C_CR1_PE      (1u << 0)
#define I2C_CR1_START   (1u << 8)
#define I2C_CR1_STOP    (1u << 9)
#define I2C_CR1_ACK     (1u << 10)
#define I2C_CR1_SWRST   (1u << 15)
#define I2C_SR1_SB      (1u << 0)
#define I2C_SR1_ADDR    (1u << 1)
#define I2C_SR1_BTF     (1u << 2)
#define I2C_SR1_RXNE    (1u << 6)
#define I2C_SR1_TXE     (1u << 7)
#define I2C_SR2_BUSY    (1u << 1)
#define I2C_SR2_MSL     (1u << 0)

// ---------------------------------------------------------------------------
// SDIO
// ---------------------------------------------------------------------------
typedef struct {
    __IO uint32_t POWER;
    __IO uint32_t CLKCR;
    __IO uint32_t ARG;
    __IO uint32_t CMD;
    __IO uint32_t RESPCMD;
    __IO uint32_t RESP1;
    __IO uint32_t RESP2;
    __IO uint32_t RESP3;
    __IO uint32_t RESP4;
    __IO uint32_t DTIMER;
    __IO uint32_t DLEN;
    __IO uint32_t DCTRL;
    __IO uint32_t DCOUNT;
    __IO uint32_t STA;
    __IO uint32_t ICR;
    __IO uint32_t MASK;
    uint32_t RESERVED[2];
    __IO uint32_t FIFOCNT;
    uint32_t RESERVED2[13];
    __IO uint32_t FIFO;
} SDIO_TypeDef;

#define SDIO_BASE 0x40012C00u
#define SDIO ((SDIO_TypeDef *)SDIO_BASE)

#define SDIO_POWER_PWRCTRL(x) ((uint32_t)(x) << 0)
#define SDIO_CLKCR_CLKDIV(x)  ((uint32_t)(x) << 0)
#define SDIO_CLKCR_CLKEN      (1u << 8)
#define SDIO_CLKCR_PWRSAV     (1u << 9)
#define SDIO_CLKCR_BYPASS     (1u << 10)
#define SDIO_CLKCR_WIDBUS_4   (1u << 11)
#define SDIO_CMD_CMDINDEX(x)  ((uint32_t)(x) << 0)
#define SDIO_CMD_WAITRESP(x)  ((uint32_t)(x) << 6)
#define SDIO_CMD_WAITINT      (1u << 8)
#define SDIO_CMD_WAITPEND     (1u << 9)
#define SDIO_CMD_CPSMEN       (1u << 10)
#define SDIO_CMD_SDIOSUSPEND  (1u << 11)
#define SDIO_CMD_ENCMDCOMPL   (1u << 12)
#define SDIO_CMD_NIEN         (1u << 13)
#define SDIO_CMD_CEATACMD     (1u << 14)
#define SDIO_STA_CCRCFAIL     (1u << 0)
#define SDIO_STA_DCRCFAIL     (1u << 1)
#define SDIO_STA_CTIMEOUT     (1u << 2)
#define SDIO_STA_DTIMEOUT     (1u << 3)
#define SDIO_STA_TXUNDERR     (1u << 4)
#define SDIO_STA_RXOVERR      (1u << 5)
#define SDIO_STA_CMDREND      (1u << 6)
#define SDIO_STA_CMDSENT      (1u << 7)
#define SDIO_STA_DATAEND      (1u << 8)
#define SDIO_STA_STBITERR     (1u << 9)
#define SDIO_STA_DBCKEND      (1u << 10)
#define SDIO_STA_CMDACT       (1u << 11)
#define SDIO_STA_TXACT        (1u << 12)
#define SDIO_STA_RXACT        (1u << 13)
#define SDIO_STA_TXFIFOHE     (1u << 14)
#define SDIO_STA_RXFIFOHF     (1u << 15)
#define SDIO_STA_TXFIFOF      (1u << 16)
#define SDIO_STA_RXFIFOF      (1u << 17)
#define SDIO_STA_TXFIFOE      (1u << 18)
#define SDIO_STA_RXFIFOE      (1u << 19)
#define SDIO_STA_TXDAVL       (1u << 20)
#define SDIO_STA_RXDAVL       (1u << 21)
#define SDIO_STA_SDIOIT       (1u << 22)
#define SDIO_ICR_ALL          0x00FFFFFFu
#define SDIO_DCTRL_DTEN        (1u << 0)
#define SDIO_DCTRL_DTDIR       (1u << 1)
#define SDIO_DCTRL_DTMODE      (1u << 2)
#define SDIO_DCTRL_DMAEN       (1u << 3)
#define SDIO_DCTRL_DBLOCKSIZE(x) ((uint32_t)(x) << 4)
#define SDIO_DCTRL_RWSTART     (1u << 8)
#define SDIO_DCTRL_RWSTOP      (1u << 9)

// ---------------------------------------------------------------------------
// FMC (SRAM + 8080 LCD)
// ---------------------------------------------------------------------------
#define FMC_BASE      0xA0000000u
#define FMC_BCR1      (*(__IO uint32_t *)(FMC_BASE + 0x00))
#define FMC_BTR1      (*(__IO uint32_t *)(FMC_BASE + 0x04))
#define FMC_BCR2      (*(__IO uint32_t *)(FMC_BASE + 0x08))
#define FMC_BTR2      (*(__IO uint32_t *)(FMC_BASE + 0x0C))
#define FMC_BCR3      (*(__IO uint32_t *)(FMC_BASE + 0x10))
#define FMC_BTR3      (*(__IO uint32_t *)(FMC_BASE + 0x14))
#define FMC_BCR4      (*(__IO uint32_t *)(FMC_BASE + 0x18))
#define FMC_BTR4      (*(__IO uint32_t *)(FMC_BASE + 0x1C))
#define FMC_PCR       (*(__IO uint32_t *)(FMC_BASE + 0x40))
#define FMC_SR        (*(__IO uint32_t *)(FMC_BASE + 0x44))
#define FMC_PMEM      (*(__IO uint32_t *)(FMC_BASE + 0x48))
#define FMC_PATT      (*(__IO uint32_t *)(FMC_BASE + 0x4C))
#define FMC_BWTR1     (*(__IO uint32_t *)(FMC_BASE + 0x104))
#define FMC_BWTR2     (*(__IO uint32_t *)(FMC_BASE + 0x10C))
#define FMC_BWTR3     (*(__IO uint32_t *)(FMC_BASE + 0x114))
#define FMC_BWTR4     (*(__IO uint32_t *)(FMC_BASE + 0x11C))

#define FMC_BCR_MBKEN   (1u << 0)
#define FMC_BCR_MUXEN   (1u << 1)
#define FMC_BCR_MTYP_SRAM (0u << 2)
#define FMC_BCR_MWID_16 (1u << 4)
#define FMC_BCR_FACCEN  (1u << 6)
#define FMC_BCR_BURSTEN (1u << 8)
#define FMC_BCR_WAITPOL (1u << 9)
#define FMC_BCR_WRAPMOD (1u << 10)
#define FMC_BCR_WAITCFG (1u << 11)
#define FMC_BCR_WREN    (1u << 12)
#define FMC_BCR_WAITEN  (1u << 13)
#define FMC_BCR_EXTMOD  (1u << 14)
#define FMC_BCR_ASYNCWAIT (1u << 15)
#define FMC_BCR_CBURSTRW  (1u << 19)
#define FMC_BTR_ADDSET(x)  ((uint32_t)(x) << 0)
#define FMC_BTR_ADDHLD(x)  ((uint32_t)(x) << 4)
#define FMC_BTR_DATAST(x)  ((uint32_t)(x) << 8)
#define FMC_BTR_BUSTURN(x) ((uint32_t)(x) << 16)
#define FMC_BTR_CLKDIV(x)  ((uint32_t)(x) << 20)
#define FMC_BTR_DATLAT(x)  ((uint32_t)(x) << 24)
#define FMC_BTR_ACCMOD(x)  ((uint32_t)(x) << 28)

// ---------------------------------------------------------------------------
// SYSCFG / EXTI
// ---------------------------------------------------------------------------
#define SYSCFG_BASE   0x40013800u
#define SYSCFG_MEMRMP (*(__IO uint32_t *)(SYSCFG_BASE + 0x00))
#define SYSCFG_PMC    (*(__IO uint32_t *)(SYSCFG_BASE + 0x04))
#define SYSCFG_EXTICR(n) (*(__IO uint32_t *)(SYSCFG_BASE + 0x08 + 4u * (n)))

#define EXTI_BASE     0x40013C00u
#define EXTI_IMR      (*(__IO uint32_t *)(EXTI_BASE + 0x00))
#define EXTI_EMR      (*(__IO uint32_t *)(EXTI_BASE + 0x04))
#define EXTI_RTSR     (*(__IO uint32_t *)(EXTI_BASE + 0x08))
#define EXTI_FTSR     (*(__IO uint32_t *)(EXTI_BASE + 0x0C))
#define EXTI_SWIER    (*(__IO uint32_t *)(EXTI_BASE + 0x10))
#define EXTI_PR       (*(__IO uint32_t *)(EXTI_BASE + 0x14))

// ---------------------------------------------------------------------------
// USB OTG (register block layout, used by bsp_usb.c)
// ---------------------------------------------------------------------------
#define OTG_FS_BASE   0x50000000u
#define OTG_HS_BASE   0x40040000u

#define OTG_GOTGCTL      0x00
#define OTG_GOTGINT      0x04
#define OTG_GAHBCFG      0x08
#define OTG_GUSBCFG      0x0C
#define OTG_GRSTCTL      0x10
#define OTG_GINTSTS      0x14
#define OTG_GINTMSK      0x18
#define OTG_GRXSTSR      0x1C
#define OTG_GRXFSIZ      0x24
#define OTG_DIEPTXF0     0x28
#define OTG_DCFG         0x800
#define OTG_DCTL         0x804
#define OTG_DSTS         0x808
#define OTG_DIEPMSK      0x810
#define OTG_DOEPMSK      0x814
#define OTG_DAINT        0x818
#define OTG_DAINTMSK     0x81C
#define OTG_DVBUSDIS     0x828
#define OTG_DVBUSPULSE   0x82C
#define OTG_DIEPCTL(n)   (0x900 + 0x20u * (n))
#define OTG_DIEPINT(n)   (0x908 + 0x20u * (n))
#define OTG_DIEPTSIZ(n)  (0x910 + 0x20u * (n))
#define OTG_DIEPDMA(n)   (0x914 + 0x20u * (n))
#define OTG_DTXFSTS(n)   (0x918 + 0x20u * (n))

#define OTG_HCFG         0x400
#define OTG_HFIR         0x404
#define OTG_HNPTXSTS     0x410
#define OTG_HPRT0        0x440
#define OTG_HCCHAR(n)    (0x500 + 0x20u * (n))
#define OTG_HCINT(n)     (0x508 + 0x20u * (n))
#define OTG_HCINTMSK(n)  (0x50C + 0x20u * (n))
#define OTG_HCTSIZ(n)    (0x510 + 0x20u * (n))
#define OTG_HCDMA(n)     (0x514 + 0x20u * (n))

#define USB_OTG_REG(base, off) (*(__IO uint32_t *)((base) + (off)))

// ---------------------------------------------------------------------------
// Timers used by the lite board (TIM12 backlight, TIM2 buzzer)
// ---------------------------------------------------------------------------
#define TIM5  ((TIM_TypeDef *)TIM5_BASE)
#define TIM12 ((TIM_TypeDef *)TIM12_BASE)

#define TIM_CCMR2_OC3M_PWM1 (6u << 4)
#define TIM_CCMR2_OC3PE     (1u << 3)
#define TIM_CCER_CC3E   (1u << 8)
#define TIM_CCER_CC3P   (1u << 9)
#define TIM_CCER_CC2P   (1u << 5)

// ---------------------------------------------------------------------------
// Common helpers
// ---------------------------------------------------------------------------
#define BIT(n) (1u << (n))

static inline void reg_set(volatile uint32_t *reg, uint32_t mask) { *reg |= mask; }
static inline void reg_clr(volatile uint32_t *reg, uint32_t mask) { *reg &= ~mask; }
static inline void reg_mod(volatile uint32_t *reg, uint32_t mask, uint32_t val)
{
    *reg = (*reg & ~mask) | (val & mask);
}

#endif // STM32F429_REGS_H
