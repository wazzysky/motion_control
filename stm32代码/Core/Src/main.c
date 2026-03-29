/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body - 适配 TT马达 & TB6612 (PSC=1, ARR=2099)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h"
#include "usbd_cdc.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h> // 用于 abs 函数
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// 【关键修改】这里改回 2099，匹配 PSC=1, ARR=2099 的高分辨率配置
#define MAX_PWM_VALUE 2099 
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
extern uint8_t g_rxBuffer[RX_BUFFER_SIZE];
extern volatile uint32_t g_rxDataLen;
extern volatile uint8_t g_rxDataFlag;

uint8_t tx_buffer[128]; // 发送缓冲区
uint32_t last_cmd_tick = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void set_motor_speed(int motor_num, int pwm_value);
int clamp(int val, int min, int max);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// 辅助限幅函数
int clamp(int val, int min, int max) {
    if (val > max) return max;
    if (val < min) return min;
    return val;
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
  MX_USB_DEVICE_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */

  // --- 1. 启动正确的 PWM 通道 (拉链式布局) ---
  // 左前 (FL): PA2 -> TIM2_CH3
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
  
  // 右前 (FR): PB3 -> TIM2_CH2
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2); 
  
  // 左后 (RL): PB0 -> TIM3_CH3
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
  
  // 右后 (RR): PB9 -> TIM4_CH4
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);

  // --- 2. 开启 TB6612 驱动芯片 (拉高 STBY 引脚) ---
  // 注意：确保这里的宏定义与 gpio.h 里的一致 (可能是 L_STBT_Pin 或 L_STBY_Pin)
  HAL_GPIO_WritePin(L_STBT_GPIO_Port, L_STBT_Pin, GPIO_PIN_SET); 
  HAL_GPIO_WritePin(R_STBY_GPIO_Port, R_STBY_Pin, GPIO_PIN_SET);

  // 初始化停车
  set_motor_speed(1, 0);
  set_motor_speed(2, 0);
  set_motor_speed(3, 0);
  set_motor_speed(4, 0);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  
  // 初始化时间戳，防止刚上电就误触发（可选）
  last_cmd_tick = HAL_GetTick(); 

  while (1)
  {
    /* USER CODE END WHILE */
    
    // --- 逻辑 1: 处理接收到的串口数据 ---
    if (g_rxDataFlag == 1) 
    {
        g_rxDataFlag = 0; 
        int v1, v2, v3, v4;
        
        // 解析格式: "<v1,v2,v3,v4>"
        if (sscanf((char*)g_rxBuffer, "<%d,%d,%d,%d>", &v1, &v2, &v3, &v4) == 4)
        {
            // 【关键步骤】喂狗：收到有效指令，更新时间戳
            last_cmd_tick = HAL_GetTick();

            set_motor_speed(1, v1);
            set_motor_speed(2, v2);
            set_motor_speed(3, v3);
            set_motor_speed(4, v4);

            // 回复 OK
            // sprintf((char*)tx_buffer, "OK:%d,%d,%d,%d\r\n", v1, v2, v3, v4);
            // CDC_Transmit_FS(tx_buffer, strlen((char*)tx_buffer));
        }
    }

    // --- 逻辑 2: 超时安全保护 (看门狗) ---
    // 如果当前时间 - 上次收到指令时间 > 500ms，说明上位机可能死机或断开了
    if ((HAL_GetTick() - last_cmd_tick) > 500) 
    {
        // 强制停车
        set_motor_speed(1, 0);
        set_motor_speed(2, 0);
        set_motor_speed(3, 0);
        set_motor_speed(4, 0);
    }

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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
/**
  * @brief  适配 TB6612 的电机控制 (0-2099)
  * @param  motor_num: 1=FL, 2=FR, 3=RL, 4=RR
  * @param  pwm_value: -2099 到 +2099
  */
void set_motor_speed(int motor_num, int pwm_value)
{
    // 1. 限幅到 2099
    int speed = clamp(pwm_value, -MAX_PWM_VALUE, MAX_PWM_VALUE);
    uint32_t pwm_abs = abs(speed);

    // 2. TB6612 逻辑: 正转(AIN1=H, AIN2=L), 反转(AIN1=L, AIN2=H)
    // 定义局部变量方便操作
    GPIO_TypeDef* PORT_IN1; uint16_t PIN_IN1;
    GPIO_TypeDef* PORT_IN2; uint16_t PIN_IN2;
    TIM_HandleTypeDef* TIM_HANDLE;
    uint32_t TIM_CHANNEL;

    // 根据电机编号映射引脚 (对应拉链式布局)
    switch (motor_num)
    {
        case 1: // FL (左前)
            PORT_IN1 = L_AIN1_GPIO_Port; PIN_IN1 = L_AIN1_Pin;
            PORT_IN2 = L_AIN2_GPIO_Port; PIN_IN2 = L_AIN2_Pin;
            TIM_HANDLE = &htim2; TIM_CHANNEL = TIM_CHANNEL_3;
            break;
        case 2: // FR (右前)
            PORT_IN1 = R_AIN1_GPIO_Port; PIN_IN1 = R_AIN1_Pin;
            PORT_IN2 = R_AIN2_GPIO_Port; PIN_IN2 = R_AIN2_Pin;
            TIM_HANDLE = &htim2; TIM_CHANNEL = TIM_CHANNEL_2;
            break;
        case 3: // RL (左后) - 使用 BIN
            PORT_IN1 = L_BIN1_GPIO_Port; PIN_IN1 = L_BIN1_Pin;
            PORT_IN2 = L_BIN2_GPIO_Port; PIN_IN2 = L_BIN2_Pin;
            TIM_HANDLE = &htim3; TIM_CHANNEL = TIM_CHANNEL_3;
            break;
        case 4: // RR (右后) - 使用 BIN
            PORT_IN1 = R_BIN1_GPIO_Port; PIN_IN1 = R_BIN1_Pin;
            PORT_IN2 = R_BIN2_GPIO_Port; PIN_IN2 = R_BIN2_Pin;
            TIM_HANDLE = &htim4; TIM_CHANNEL = TIM_CHANNEL_4;
            break;
        default: return;
    }

    // 3. 执行控制
    if (speed > 0) {
        HAL_GPIO_WritePin(PORT_IN1, PIN_IN1, GPIO_PIN_SET);
        HAL_GPIO_WritePin(PORT_IN2, PIN_IN2, GPIO_PIN_RESET);
    } else if (speed < 0) {
        HAL_GPIO_WritePin(PORT_IN1, PIN_IN1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(PORT_IN2, PIN_IN2, GPIO_PIN_SET);
    } else {
        // 停车 (刹车模式: H, H 或者 自由停止: L, L)
        // 这里用 L, L 自由停止，省电
        HAL_GPIO_WritePin(PORT_IN1, PIN_IN1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(PORT_IN2, PIN_IN2, GPIO_PIN_RESET);
    }

    // 更新 PWM
    __HAL_TIM_SET_COMPARE(TIM_HANDLE, TIM_CHANNEL, pwm_abs);
}

void Error_Handler(void)
{
  __disable_irq();
  while (1) {}
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */

