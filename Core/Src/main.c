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
#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_tim.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "MyI2C.h"
#include "MPU6050.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <sys/_intsup.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define alpha  0.9f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
uint8_t ackbit = 2;
uint8_t receivebyte;
char ack[] = "no ack";
MPU_STATUS status;
volatile float Acce_Angle;
volatile float Acce_Angle_raw;
volatile float Gyro_Angle = 0;
volatile float HighPass_Angle;
volatile float Fusion_Angle;
float residual_bias[10];
MPU6050_RawData rawdata;
MPU6050_PhysicalData PhysicalData;
uint8_t bias_printed = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/*检查是否成功*/
void CheckMPUStatus(MPU_STATUS statu)
{
  if (statu != MPU_OK)
  {
    char text[64];

    int len = snprintf(text, sizeof(text), "MPU6050_ERROR = %d\r\n",(int)statu);

    if (len > 0 && len < sizeof(text))
    {
      HAL_UART_Transmit(&huart1, (uint8_t *)text,(uint16_t)len , HAL_MAX_DELAY); 
    }

    Error_Handler();
  }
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
  MX_USART1_UART_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  uint8_t receiveByte;
  char text[128];
  char text2[128];
  char text3[20];
  MPU6050_RedaReg(0x75, &receiveByte,1);      //读取who am i
  //MPU6050_RedaReg(0x6B, &receiveByte,1);    //读取电源管理寄存器
  //HAL_UART_Transmit(&huart1, &receiveByte, 1, HAL_MAX_DELAY);
  CheckMPUStatus(MPU6050_WriteReg(0x6B,0X01));    //解除睡眠模式
  //MPU6050_RedaReg(0x6B, &receiveByte,1);    //读取电源管理寄存器
  //HAL_UART_Transmit(&huart1, &receiveByte, 1, HAL_MAX_DELAY);
  CheckMPUStatus(MPU6050_SetAccelRange(Range_2g));
  CheckMPUStatus(MPU6050_SetGyroRange(Range_500));
  CheckMPUStatus(MPU6050_SetDLPF(Bandwidth_42));

  uint32_t start = HAL_GetTick();
  CheckMPUStatus(MPU6050_GyroZeroBias());
  uint32_t elapsed = HAL_GetTick() - start;

  /*static变量外部拿不到，通过只读接口取出来*/
  MPU6050_GyroBias gyroBias;
  MPU6050_GetGyroBias(&gyroBias);

  HAL_TIM_Base_Start_IT(&htim1);

  /*打印偏差值 用时2301ms*/
  int len = snprintf(text2, sizeof(text2), "bias_gx:%.6f,bias_gy:%.6f,bias_gz:%.6f,time:%d\n", gyroBias.gx,gyroBias.gy,gyroBias.gz,(int)elapsed);
  HAL_UART_Transmit(&huart1, (uint8_t *)text2, (uint16_t)len, HAL_MAX_DELAY);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    //uint32_t start2 = HAL_GetTick();

    /*打印原始数据*/
    //int len = sniprintf(text, sizeof(text), "ax:%d ay:%d az:%d gx:%d gy:%d gz:%d\r\n", (int)rawdata.ax,(int)rawdata.ay,(int)rawdata.az,(int)rawdata.gx,(int)rawdata.gy,(int)rawdata.gz);

    /*打印原始数据到vofa的格式*/
    //int len = sniprintf(text, sizeof(text), "%d,%d,%d,%d,%d,%d\n", (int)rawdata.ax,(int)rawdata.ay,(int)rawdata.az,(int)rawdata.gx,(int)rawdata.gy,(int)rawdata.gz);

    /*打印物理量数据*/
    //int len = snprintf(text, sizeof(text), "ax:%.3f ay:%.3f az:%.3f gx:%.3f gy:%.3f gz:%.3f\r\n", PhysicalData.ax,PhysicalData.ay,PhysicalData.az,PhysicalData.gx,PhysicalData.gy,PhysicalData.gz);

    /*打印物理量数据到vofa的格式*/
    //int len = snprintf(text, sizeof(text), "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n", PhysicalData.ax,PhysicalData.ay,PhysicalData.az,PhysicalData.gx,PhysicalData.gy,PhysicalData.gz,Acce_Angle_raw,Acce_Angle,Gyro_Angle,Fusion_Angle);
    //int len = snprintf(text, sizeof(text), "%.3f,%.3f,%.3f,%.3f,%.3f\n", Acce_Angle_raw,Acce_Angle,Gyro_Angle,HighPass_Angle,Fusion_Angle);

    /*打印为校准和已校准的陀螺仪数据*/

    /*打印为校准和已校准的陀螺仪数据*/
    //int len = snprintf(text, sizeof(text), "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n", PhysicalData.gx,PhysicalData.gy,PhysicalData.gz,PhysicalData.gx - gyroBias.gx,PhysicalData.gy - gyroBias.gy,PhysicalData.gz - gyroBias.gz);

    //if (len < 128) 
    //{
    //  HAL_UART_Transmit(&huart1, (uint8_t *)text,(uint16_t)len, HAL_MAX_DELAY);   //读取的正平放是14000多 反平放是19000多 结果是这块板子坏了 换过板子读数正常
    //}      

    /*打印残余零偏*/
    if (!bias_printed && MPU6050_IsResidualBiasDone())
    {
      bias_printed = 1;
      int len = snprintf(text, sizeof(text),
            "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
            residual_bias[0], residual_bias[1], residual_bias[2],
            residual_bias[3], residual_bias[4], residual_bias[5],
            residual_bias[6], residual_bias[7], residual_bias[8],
            residual_bias[9]);
        HAL_UART_Transmit(&huart1, (uint8_t *)text, (uint16_t)len, HAL_MAX_DELAY);
    }

    HAL_Delay(5);

    //uint32_t elapsed2 = HAL_GetTick() - start2;
    //int len2 = snprintf(text3, sizeof(text3), "%d\n", (int)elapsed2);
    //HAL_UART_Transmit(&huart1, (uint8_t *)text3,(uint16_t)len2, HAL_MAX_DELAY);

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
}

/* USER CODE BEGIN 4 */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim == &htim1)
  {
    static uint8_t count1 = 0;
    static uint8_t first = 0;
    count1 ++;
    if (count1 == 5)
    {
      if (MPU6050_ReadRawData(&rawdata) == MPU_OK)
      {
          MPU6050_ConvertRawToPhysicalUnits(rawdata, &PhysicalData);
          MPU6050_CompensateGyro(&PhysicalData);

          /*加速度计原始角度*/
          Acce_Angle_raw = atan2f(-PhysicalData.ay, PhysicalData.az)
                      * 180.0f / 3.1415926f;

          if (first == 0)
          {
            /*初始化滤波角度*/
            Acce_Angle = Acce_Angle_raw;
            Fusion_Angle = Acce_Angle_raw;
            first = 1;
          }
          else
          {
            /*加速度计一阶低通滤波*/
            Acce_Angle += (1.0f - alpha)*(Acce_Angle_raw - Acce_Angle);

            /*陀螺仪独立积分角度*/
            Gyro_Angle += (-PhysicalData.gx) * 0.005f;

            /*互补滤波角度*/
            Fusion_Angle = alpha * (Fusion_Angle + (-PhysicalData.gx) * 0.005f) + (1.0f - alpha)*Acce_Angle_raw;

            /*陀螺仪高通滤波*/
            HighPass_Angle = Fusion_Angle - Acce_Angle;

            MPU6050_MeasureResidualBias(PhysicalData.gx,residual_bias);
          }
      }
      count1 = 0;
    }
  }
}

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
