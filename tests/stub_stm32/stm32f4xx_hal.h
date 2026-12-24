/* Just enough of the STM32F4 HAL to build the relay firmware on the host. */
#ifndef STUB_STM32F4XX_HAL_H
#define STUB_STM32F4XX_HAL_H

#include <stdint.h>
#include <stddef.h>

typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct { int unused; } GPIO_TypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
typedef struct {
    uint32_t Pin, Mode, Pull, Speed, Alternate;
} GPIO_InitTypeDef;
typedef struct {
    uint32_t Mode, Direction, DataSize, CLKPolarity, CLKPhase, NSS,
             BaudRatePrescaler, FirstBit, TIMode, CRCCalculation,
             CRCPolynomial;
} SPI_InitTypeDef;
typedef struct { void *Instance; SPI_InitTypeDef Init; } SPI_HandleTypeDef;
typedef struct { void *Instance; } UART_HandleTypeDef;
typedef struct {
    uint32_t PLLState, PLLSource, PLLM, PLLN, PLLP, PLLQ;
} RCC_PLLInitTypeDef;
typedef struct {
    uint32_t OscillatorType, HSIState, HSICalibrationValue;
    RCC_PLLInitTypeDef PLL;
} RCC_OscInitTypeDef;
typedef struct {
    uint32_t ClockType, SYSCLKSource, AHBCLKDivider, APB1CLKDivider,
             APB2CLKDivider;
} RCC_ClkInitTypeDef;

extern GPIO_TypeDef stub_gpio;
#define GPIOA (&stub_gpio)
#define GPIOB (&stub_gpio)
#define GPIOC (&stub_gpio)
#define SPI1   ((void *)&stub_gpio)
#define USART3 ((void *)&stub_gpio)

#define GPIO_PIN_0 0x0001U
#define GPIO_PIN_5 0x0020U
#define GPIO_PIN_6 0x0040U
#define GPIO_PIN_7 0x0080U
#define GPIO_PIN_8 0x0100U
#define GPIO_PIN_11 0x0800U

enum {
    GPIO_MODE_AF_PP, GPIO_MODE_OUTPUT_PP, GPIO_MODE_INPUT, GPIO_NOPULL,
    GPIO_SPEED_FREQ_VERY_HIGH, GPIO_SPEED_FREQ_LOW, GPIO_AF5_SPI1,
    SPI_MODE_MASTER, SPI_DIRECTION_2LINES, SPI_DATASIZE_8BIT,
    SPI_POLARITY_LOW, SPI_PHASE_1EDGE, SPI_NSS_SOFT,
    SPI_BAUDRATEPRESCALER_16, SPI_FIRSTBIT_MSB, SPI_TIMODE_DISABLE,
    SPI_CRCCALCULATION_DISABLE, RCC_OSCILLATORTYPE_HSI, RCC_HSI_ON,
    RCC_HSICALIBRATION_DEFAULT, RCC_PLL_ON, RCC_PLLSOURCE_HSI,
    RCC_PLLP_DIV4, RCC_CLOCKTYPE_SYSCLK, RCC_CLOCKTYPE_PCLK1,
    RCC_CLOCKTYPE_PCLK2, RCC_SYSCLKSOURCE_PLLCLK, RCC_SYSCLK_DIV1,
    RCC_HCLK_DIV2, RCC_HCLK_DIV1, FLASH_LATENCY_2
};

#define HAL_MAX_DELAY 0xFFFFFFFFU
#define __HAL_RCC_PWR_CLK_ENABLE()   ((void)0)
#define __HAL_RCC_SPI1_CLK_ENABLE()  ((void)0)
#define __HAL_RCC_GPIOA_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOB_CLK_ENABLE() ((void)0)
#define __disable_irq()              ((void)0)

uint32_t HAL_GetTick(void);
void     HAL_Delay(uint32_t ms);
void     HAL_Init(void);
HAL_StatusTypeDef HAL_RCC_OscConfig(RCC_OscInitTypeDef *c);
HAL_StatusTypeDef HAL_RCC_ClockConfig(RCC_ClkInitTypeDef *c, uint32_t latency);
HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef *h);
void     HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init);
void     HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState s);
void     HAL_UART_IRQHandler(UART_HandleTypeDef *h);
void     HAL_GPIO_EXTI_IRQHandler(uint16_t pin);

#endif
