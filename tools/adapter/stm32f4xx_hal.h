/*
 * stm32f4xx_hal.h — a stand-in for the STM32 HAL, just enough for Core/Src/main.c to compile
 * and run on a computer in real time. The implementation is in hal_live.c.
 */
#ifndef STM32F4XX_HAL_SIM_H
#define STM32F4XX_HAL_SIM_H

#include <stdint.h>
#include <stddef.h>

typedef enum { HAL_OK = 0x00U, HAL_ERROR = 0x01U, HAL_BUSY = 0x02U, HAL_TIMEOUT = 0x03U } HAL_StatusTypeDef;
typedef enum { DISABLE = 0, ENABLE = 1 } FunctionalState;

/* The peripheral registers, as far as the firmware compares handles with them */
#define USART1 ((void *) 0x40011000U)
#define USART2 ((void *) 0x40004400U)
#define SPI1   ((void *) 0x40013000U)
#define ADC1   ((void *) 0x40012000U)
#define CAN1   ((void *) 0x40006400U)
#define CAN2   ((void *) 0x40006800U)

typedef struct { int unused; } GPIO_TypeDef;
extern GPIO_TypeDef *GPIOA, *GPIOB, *GPIOC, *GPIOD, *GPIOE, *GPIOH, *GPIOG, *GPIOI;
#define GPIO_PIN_0  0x0001U
#define GPIO_PIN_1  0x0002U
#define GPIO_PIN_2  0x0004U
#define GPIO_PIN_3  0x0008U
#define GPIO_PIN_4  0x0010U
#define GPIO_PIN_5  0x0020U
#define GPIO_PIN_6  0x0040U
#define GPIO_PIN_7  0x0080U
#define GPIO_PIN_8  0x0100U
#define GPIO_PIN_9  0x0200U
#define GPIO_PIN_10 0x0400U
#define GPIO_PIN_11 0x0800U
#define GPIO_PIN_12 0x1000U
#define GPIO_PIN_13 0x2000U
#define GPIO_PIN_14 0x4000U
#define GPIO_PIN_15 0x8000U
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET } GPIO_PinState;
typedef struct { uint32_t Pin, Mode, Pull, Speed, Alternate; } GPIO_InitTypeDef;
#define GPIO_MODE_OUTPUT_PP 1U
#define GPIO_MODE_INPUT     0U
#define GPIO_MODE_IT_RISING 2U
#define GPIO_MODE_AF_PP     3U
#define GPIO_NOPULL         0U
#define GPIO_PULLUP         1U
#define GPIO_PULLDOWN       2U
#define GPIO_SPEED_FREQ_LOW 0U
#define GPIO_SPEED_FREQ_VERY_HIGH 3U
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state);
void HAL_GPIO_TogglePin(GPIO_TypeDef *port, uint16_t pin);
typedef enum { USART1_IRQn = 37, USART2_IRQn = 38 } IRQn_Type;
#define HAL_NVIC_EnableIRQ(irq) ((void) 0)
#define HAL_NVIC_SetPriority(irq, a, b) ((void) 0)

typedef struct {
	uint32_t StdId, ExtId, IDE, RTR, DLC;
	uint32_t TransmitGlobalTime;
	uint32_t Timestamp, FilterMatchIndex;
} CAN_RxHeaderTypeDef;
typedef struct { uint32_t StdId, ExtId, IDE, RTR, DLC, TransmitGlobalTime; } CAN_TxHeaderTypeDef;
typedef struct {
	uint32_t Prescaler, Mode, SyncJumpWidth, TimeSeg1, TimeSeg2, TimeTriggeredMode;
	uint32_t AutoBusOff, AutoWakeUp, AutoRetransmission, ReceiveFifoLocked, TransmitFifoPriority;
} CAN_InitTypeDef;
typedef struct { void *Instance; CAN_InitTypeDef Init; uint32_t ErrorCode; int State; } CAN_HandleTypeDef;
typedef struct {
	uint32_t FilterIdHigh, FilterIdLow, FilterMaskIdHigh, FilterMaskIdLow, FilterFIFOAssignment;
	uint32_t FilterBank, FilterMode, FilterScale, FilterActivation, SlaveStartFilterBank;
} CAN_FilterTypeDef;
#define CAN_MODE_NORMAL 0U
#define CAN_SJW_1TQ 0U
#define CAN_BS1_13TQ 8U
#define CAN_BS2_2TQ 1U
#define CAN_TX_MAILBOX0 0U
#define CAN_ID_STD 0U
#define CAN_RTR_DATA 0U
#define CAN_FILTERMODE_IDMASK 0U
#define CAN_FILTERSCALE_32BIT 0U
#define CAN_RX_FIFO0 0U
#define CAN_RX_FIFO1 1U
#define CAN_IT_RX_FIFO0_MSG_PENDING 0x00008000U
#define CAN_IT_RX_FIFO1_MSG_PENDING 0x00010000U
#define CAN_IT_ERROR 0x00000010U
HAL_StatusTypeDef HAL_CAN_Init(CAN_HandleTypeDef *hcan);
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *hcan, CAN_FilterTypeDef *filter);
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *hcan);
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *hcan, uint32_t activeIts);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *hcan, CAN_TxHeaderTypeDef *header, uint8_t data[], uint32_t *mailbox);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *hcan, uint32_t fifo, CAN_RxHeaderTypeDef *header, uint8_t data[]);
HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef *hcan);
HAL_StatusTypeDef HAL_CAN_Reset(CAN_HandleTypeDef *hcan);
uint32_t HAL_CAN_GetError(CAN_HandleTypeDef *hcan);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *hcan);
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan);
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan);
void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan);

typedef struct { uint32_t BaudRate, WordLength, StopBits, Parity, Mode, HwFlowCtl, OverSampling; } UART_InitTypeDef;
typedef struct { void *Instance; UART_InitTypeDef Init; volatile int gState; volatile int RxState; uint32_t ErrorCode; } UART_HandleTypeDef;
#define HAL_UART_STATE_READY 0x20U
#define HAL_UART_STATE_BUSY_RX 0x22U
#define HAL_UART_ERROR_ORE 0x08U
#define HAL_UART_ERROR_NONE 0U
#define UART_WORDLENGTH_8B 0U
#define UART_STOPBITS_1 0U
#define UART_PARITY_NONE 0U
#define UART_MODE_TX_RX 0U
#define UART_HWCONTROL_NONE 0U
#define UART_OVERSAMPLING_16 0U
#define UART_IT_RXNE 0x0020U
#define __HAL_UART_ENABLE_IT(h, i) ((void) 0)
#define __HAL_UART_CLEAR_PEFLAG(h) ((void) (h))
#define __HAL_UART_CLEAR_FEFLAG(h) ((void) (h))
#define __HAL_UART_CLEAR_NEFLAG(h) ((void) (h))
#define __HAL_UART_CLEAR_OREFLAG(h) ((void) (h))
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *huart);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *huart, uint8_t *data, uint16_t length, uint32_t timeout);
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *huart, uint8_t *data, uint16_t length);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *huart, uint8_t *data, uint16_t length);
HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *huart);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart);

typedef struct {
	uint32_t Mode, Direction, DataSize, CLKPolarity, CLKPhase, NSS, BaudRatePrescaler;
	uint32_t FirstBit, TIMode, CRCCalculation, CRCPolynomial;
} SPI_InitTypeDef;
typedef struct { void *Instance; SPI_InitTypeDef Init; } SPI_HandleTypeDef;
#define SPI_MODE_MASTER 0x0100U
#define SPI_DIRECTION_2LINES 0U
#define SPI_DATASIZE_8BIT 0U
#define SPI_POLARITY_LOW 0U
#define SPI_PHASE_1EDGE 0U
#define SPI_NSS_SOFT 0x0200U
#define SPI_BAUDRATEPRESCALER_2 0U
#define SPI_FIRSTBIT_MSB 0U
#define SPI_TIMODE_DISABLE 0U
#define SPI_CRCCALCULATION_DISABLE 0U
HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef *hspi);

typedef struct {
	uint32_t ClockPrescaler, Resolution, ScanConvMode, ContinuousConvMode, DiscontinuousConvMode;
	uint32_t ExternalTrigConvEdge, ExternalTrigConv, DataAlign, NbrOfConversion, DMAContinuousRequests, EOCSelection;
} ADC_InitTypeDef;
typedef struct { void *Instance; ADC_InitTypeDef Init; uint32_t ErrorCode; int State; } ADC_HandleTypeDef;
typedef struct { uint32_t Channel, Rank, SamplingTime; } ADC_ChannelConfTypeDef;
typedef struct {
	uint32_t InjectedChannel, InjectedRank, InjectedNbrOfConversion, InjectedSamplingTime;
	uint32_t ExternalTrigInjecConvEdge, ExternalTrigInjecConv, AutoInjectedConv, InjectedDiscontinuousConvMode;
	uint32_t InjectedOffset;
} ADC_InjectionConfTypeDef;
#define ADC_CLOCK_SYNC_PCLK_DIV8 0x00010000U
#define ADC_RESOLUTION_12B 0U
#define ADC_DATAALIGN_RIGHT 0U
#define ADC_EOC_SINGLE_CONV 0x00000400U
#define ADC_EXTERNALTRIGCONVEDGE_NONE 0U
#define ADC_SOFTWARE_START 0x40000000U
#define ADC_EXTERNALTRIGINJECCONVEDGE_NONE 0U
#define ADC_INJECTED_SOFTWARE_START 0x01000000U
#define ADC_SAMPLETIME_3CYCLES 0U
#define ADC_SAMPLETIME_84CYCLES 4U
#define ADC_SAMPLETIME_144CYCLES 5U
#define ADC_SAMPLETIME_480CYCLES 7U
#define ADC_CHANNEL_TEMPSENSOR 16U
#define ADC_CHANNEL_VREFINT 17U
#define ADC_CHANNEL_VBAT 18U
#define ADC_INJECTED_RANK_1 1U
#define ADC_INJECTED_RANK_2 2U
#define ADC_INJECTED_RANK_3 3U
HAL_StatusTypeDef HAL_ADC_Init(ADC_HandleTypeDef *hadc);
HAL_StatusTypeDef HAL_ADC_ConfigChannel(ADC_HandleTypeDef *hadc, ADC_ChannelConfTypeDef *config);
HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef *hadc);
HAL_StatusTypeDef HAL_ADC_Stop(ADC_HandleTypeDef *hadc);
HAL_StatusTypeDef HAL_ADC_PollForConversion(ADC_HandleTypeDef *hadc, uint32_t timeout);
HAL_StatusTypeDef HAL_ADC_Start_IT(ADC_HandleTypeDef *hadc);
HAL_StatusTypeDef HAL_ADCEx_InjectedStart_IT(ADC_HandleTypeDef *hadc);
HAL_StatusTypeDef HAL_ADCEx_InjectedStart(ADC_HandleTypeDef *hadc);
HAL_StatusTypeDef HAL_ADCEx_InjectedPollForConversion(ADC_HandleTypeDef *hadc, uint32_t timeout);
HAL_StatusTypeDef HAL_ADCEx_InjectedConfigChannel(ADC_HandleTypeDef *hadc, ADC_InjectionConfTypeDef *config);
uint32_t HAL_ADCEx_InjectedGetValue(ADC_HandleTypeDef *hadc, uint32_t rank);
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *hadc);
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc);
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc);

typedef struct {
	uint32_t OscillatorType, HSEState, LSEState, HSIState, HSICalibrationValue, LSIState;
	struct { uint32_t PLLState, PLLSource, PLLM, PLLN, PLLP, PLLQ; } PLL;
} RCC_OscInitTypeDef;
typedef struct { uint32_t ClockType, SYSCLKSource, AHBCLKDivider, APB1CLKDivider, APB2CLKDivider; } RCC_ClkInitTypeDef;
#define RCC_OSCILLATORTYPE_HSE 1U
#define RCC_HSE_ON 0x10000U
#define RCC_PLL_ON 2U
#define RCC_PLLSOURCE_HSE 2U
#define RCC_PLLP_DIV2 2U
#define RCC_CLOCKTYPE_SYSCLK 1U
#define RCC_CLOCKTYPE_HCLK 2U
#define RCC_CLOCKTYPE_PCLK1 4U
#define RCC_CLOCKTYPE_PCLK2 8U
#define RCC_SYSCLKSOURCE_PLLCLK 2U
#define RCC_SYSCLK_DIV1 0U
#define RCC_HCLK_DIV4 5U
#define FLASH_LATENCY_5 5U
#define PWR_REGULATOR_VOLTAGE_SCALE1 3U
#define __HAL_RCC_GPIOA_CLK_ENABLE() ((void) 0)
#define __HAL_RCC_GPIOB_CLK_ENABLE() ((void) 0)
#define __HAL_RCC_GPIOC_CLK_ENABLE() ((void) 0)
#define __HAL_RCC_GPIOD_CLK_ENABLE() ((void) 0)
#define __HAL_RCC_GPIOE_CLK_ENABLE() ((void) 0)
#define __HAL_RCC_GPIOH_CLK_ENABLE() ((void) 0)
#define __HAL_RCC_PWR_CLK_ENABLE() ((void) 0)
#define __HAL_PWR_VOLTAGESCALING_CONFIG(x) ((void) 0)
HAL_StatusTypeDef HAL_RCC_OscConfig(RCC_OscInitTypeDef *init);
HAL_StatusTypeDef HAL_RCC_ClockConfig(RCC_ClkInitTypeDef *init, uint32_t latency);

/* The independent watchdog: the firmware writes its registers itself */
typedef struct { volatile uint32_t KR, PR, RLR, SR; } IWDG_TypeDef;
extern IWDG_TypeDef *IWDG;
#define IWDG_PR_PR_2 4U
void simWatchdogFrozen(void);
#define __HAL_DBGMCU_FREEZE_IWDG() simWatchdogFrozen()
#define __WFI() simSleep()

HAL_StatusTypeDef HAL_Init(void);
void HAL_Delay(uint32_t delay);
void HAL_IncTick(void);
uint32_t HAL_GetTick(void);
void Error_Handler(void);

#endif
