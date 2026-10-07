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
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <stdbool.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct duty
{
    float d_u;
    float d_v;
    float d_w;
} duty_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define PI 3.14159265358979323846
#define SQRT3 1.73205080756887729353
#define deg_to_rad(a) (PI * (a) / 180)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
duty_t svpwm(float phi, float d, float q);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/**
 * @brief 笛卡尔坐标系下的svpwm
 *
 * @param phi 转子角度 单位为弧度
 * @param d d轴强度单位比例
 * @param q q轴强度单位比例
 * @return duty_t 三相桥臂占空比
 */
duty_t svpwm(float phi, float d, float q)
{
  const float rad60 = deg_to_rad(60);   // 60度对应的弧度  const 声明这个变量为一个常量 不再修改
  const int v[6][3] = { { 1, 0, 0 },  
                        { 1, 1, 0 },
                        { 0, 1, 0 }, 
                        { 0, 1, 1 }, 
                        { 0, 0, 1 }, 
                        { 1, 0, 1 } }; // 六个扇区的向量

  const int K_to_sector[] = {4,6,5,5,3,1,2,2};  // K = 4A + 2B + C
  float cos_phi = cosf(phi);   // 计算phi的余弦值
  float sin_phi = sinf(phi);   // 计算phi的正弦值
  float alpha = d * cos_phi - q * sin_phi;  // alpha轴分量
  float beta = d * sin_phi + q * cos_phi;   // beta轴分量

  bool A = beta > 0;  // 判断beta是否大于0
  bool B = fabs(beta) > fabs(alpha) * SQRT3;  // 判断beta的绝对值是否大于alpha的绝对值乘以根号3
  bool C = alpha > 0;  // 判断alpha是否大于0

  int K = 4 * A + 2 * B + C;  // 计算K值
  int sector = K_to_sector[K];  // 根据K值查找扇区

  float t_m = sin(sector * rad60 ) * alpha - cos(sector * rad60) * beta;  // 计算t_m
  float t_n = beta *cos(sector * rad60 - rad60) - alpha * sin(sector * rad60 - rad60);  // 计算t_n
  float t_0 = 1 - t_m - t_n;  // 计算t_0

  duty_t duty;
  duty.d_u = (t_m * v[sector - 1][0] + t_n * v[sector % 6][0] + t_0 / 2);  // 计算duty.d_u
  duty.d_v = (t_m * v[sector - 1][1] + t_n * v[sector % 6][1] + t_0 / 2);  // 计算duty.d_v
  duty.d_w = (t_m * v[sector - 1][2] + t_n * v[sector % 6][2] + t_0 / 2);  // 计算duty.d_w
  return duty;  // 返回duty结构体 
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
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    for (float phi = 0; phi < 360; phi += 1)
    {
      duty_t duty = svpwm(deg_to_rad(phi), 0, 1); // 调用svpwm函数计算占空比
      // 在这里可以使用duty.d_u、duty.d_v、duty.d_w来控制PWM输出
      HAL_Delay(1); // 延时10ms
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
