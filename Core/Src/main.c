/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "i2c.h"
#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_uart.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include"servo.h"
#include"mpu6050.h"
#include"motion_app.h"
#include "stdio.h"
#include "string.h"
#include <stdint.h>
#include"usb.h"
#include "app_proto.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */


/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
char uart[100];

volatile uint32_t g_ms = 0;  // 定义全局毫秒计数
static uint32_t s_next_state_ms = 0;


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
//提供motion时基
uint32_t Motion_GetMs(void) 
{
    return HAL_GetTick();
}
//按键消抖
uint8_t Read_Key(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin, uint32_t *last_tick, GPIO_PinState *last_state) 
{
    GPIO_PinState current_state = HAL_GPIO_ReadPin(GPIOx, GPIO_Pin);
    uint32_t now = HAL_GetTick();
    
    if (*last_state == GPIO_PIN_SET && current_state == GPIO_PIN_RESET) {
        if (now - *last_tick > 200) { // 200ms 消抖
            *last_tick = now;
            *last_state = current_state;
            return 1; // 触发一次有效按键
        }
    }
    *last_state = current_state;
    return 0;
}
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2) {
        static uint16_t div = 0;
        Motion_Task_200Hz(); 
        if (++div % 4 == 0) {
             Sensor_Task_50Hz(); 
        }
    }
}
const char* Reset_Cause(void){

    const char *cause="unknown reset";
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST)) {
        cause= "power reset"; // 上电复位
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST)) {
        cause= "external reset"; // 外部复位
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST)) {
        cause= "software reset"; // 软件复位
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)) {
        cause= "independent watchdog reset"; // 独立看门狗复位
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST)) {
        cause= "window watchdog reset"; // 窗口看门狗复位
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_LPWRRST)) {
        cause= "low power reset"; // 低功耗复位
    }
    __HAL_RCC_CLEAR_RESET_FLAGS(); // 清除复位标志
    return cause;
} 
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
  //按键状态
  GPIO_PinState last_k1_state = GPIO_PIN_SET;
  uint32_t last_k1_tick = 0;
  GPIO_PinState last_k2_state = GPIO_PIN_SET;
  uint32_t last_k2_tick = 0;
  GPIO_PinState last_k3_state = GPIO_PIN_SET;
  uint32_t last_k3_tick = 0;
  GPIO_PinState last_k4_state = GPIO_PIN_SET;
  uint32_t last_k4_tick = 0;
  GPIO_PinState last_k5_state = GPIO_PIN_SET;
  uint32_t last_k5_tick = 0;
    
    Servo_Init();                       
    Motion_Init();                     
    BSP_USB_Init();                      
    Protocol_Init();           

    Sensor_Init();                       

    HAL_TIM_Base_Start_IT(&htim2);       /* 启动 200Hz 控制节拍 */

    Protocol_SendVersion();              //报版本 
    uint32_t clock=HAL_RCC_GetSysClockFreq();
    const char* reset_cause=Reset_Cause();
    sprintf(uart,"Project:jixiebi,Clock:%lu,Reset:%s\r\n",clock,reset_cause);
    HAL_UART_Transmit_DMA(&huart1,(uint8_t*)uart,strlen(uart));
    
    
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  
while (1) {
  uint32_t now = HAL_GetTick();
      //KEY1 (PA0) 手动模式
      if (Read_Key(GPIOA, GPIO_PIN_0, &last_k1_tick, &last_k1_state)) {
          if (!g_motion.fault_latch) {
              Motion_SetMode(0); // 0 手动
          }
      }
      //KEY2 (PA1) 自动模式
      if (Read_Key(GPIOA, GPIO_PIN_1, &last_k2_tick, &last_k2_state)) {
          if (!g_motion.fault_latch) {
              Motion_SetMode(1); // 1 自动
          }
      }
      //KEY3 (PA2) 回零模式
      if (Read_Key(GPIOA, GPIO_PIN_2, &last_k3_tick, &last_k3_state)) {
          if (!g_motion.fault_latch) {
              Motion_SetMode(2); // 2 回零
          }
      }
      //KEY4 (PA3) 独立急停
      if (Read_Key(GPIOA, GPIO_PIN_3, &last_k4_tick, &last_k4_state)) {
          Motion_EStop(); // 锁死并关 PWM
      }
      //KEY5 (PA4) 清除故障
      if (Read_Key(GPIOA, GPIO_PIN_4, &last_k5_tick, &last_k5_state)) {
          if (g_motion.fault_latch) {
              Motion_ClearFault();
          }
      }
      // LED (PC13) 状态指示
      if (g_motion.fault_latch) {
          // 故障：10Hz 极快闪
          if ((now % 100) < 50) HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
          else                  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
      } 
      else if (g_motion.mode == 2) {
          // 回零：常亮
          HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
      } 
      else if (g_motion.mode == 1) {
          // 自动：5Hz 快闪
          if ((now % 200) < 100) HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
          else                   HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
      } 
      else {
          // 手动：1Hz 慢闪
          if ((now % 1000) < 500) HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
          else                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
      }
      //25hz
    if (now != g_ms) {
          g_ms = now;
          Sensor_SetTimeMs(now);
          Protocol_Task_1ms();

          if (now >= s_next_state_ms) {
              s_next_state_ms = now + 40;   
              Protocol_SendState();
          }
      }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL_DIV1_5;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
