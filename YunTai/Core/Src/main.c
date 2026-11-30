/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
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
#include "fdcan.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bsp_fdcan.h"
#include "dm_motor_ctrl.h"
#include "my_motor.h"
#include "lcd.h"
#include "usb_serial.h"
#include "PID.h"
#include "BMI088_driver.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define PI 3.14159265358979323846
#define RADIUS 200
#define NUM_POINTS 200

float tar_x_speed = 0.0,tar_y_speed= 0.0;



float x[NUM_POINTS], y[NUM_POINTS];  // �洢���������
uint16_t i,times;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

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
bmi088_real_data_t imu;
uint8_t imu_delay;

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */
	if (htim->Instance == TIM3) {
//		motor_1_limilt();
//		motor_2_limilt();
		
	
		Serial_Logic();  //������������
//		get_x_y_error();
//		fuzzy_pid_x();		//����pid����
//		
			tar_x_speed = -Get_PID_Value(&x_pid,coord.x );	//Ŀ���ٶȼ���
			tar_y_speed = -Get_PID_Value(&y_pid,coord.y);
//		
		if(x_pid.I_Out<= -3000) x_pid.I_Out = -3000;			//�����޷�
		else if(x_pid.I_Out>= 3000) x_pid.I_Out = 3000;
		
		if(y_pid.I_Out<= -3000) y_pid.I_Out = -3000;
		else if(y_pid.I_Out>= 3000) y_pid.I_Out = 3000;
//		
		motor[Motor1].ctrl.vel_set = tar_x_speed;				//д��Ŀ���ٶ�
		motor[Motor2].ctrl.vel_set = tar_y_speed;
//		
		read_all_motor_data(&motor[Motor1]);							//��ȡ�������
		read_all_motor_data(&motor[Motor2]);
//		
		motor_1_speed_limilt();		//x������λ					
		motor_2_speed_limilt();
//		
		if(motor[Motor1].tmp.read_flag == 0)						//���Ϳ���ָ��
			dm_motor_ctrl_send(&hfdcan1, &motor[Motor1]);
		if(motor[Motor2].tmp.read_flag == 0)
			dm_motor_ctrl_send(&hfdcan1, &motor[Motor2]);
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
  MX_DMA_Init();
  MX_FDCAN1_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_TIM4_Init();
  MX_SPI1_Init();
  MX_SPI2_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
	power(1);  								//����5V
	HAL_Delay(1000); 
	
		
	bsp_fdcan_set_baud(&hfdcan1, CAN_CLASS, CAN_BR_1M);
	bsp_can_init();
	dm_motor_init();
	HAL_Delay(10);
		
//	LCD_Init(); 
//	LCD_Fill(0, 0, LCD_W, LCD_H, BLACK);	
		ALL_PID_Init();
		HAL_Delay(10);

	write_motor_data(motor[Motor1].id, 10, spd_mode, 0, 0, 0);  		//��ʼ�����
	HAL_Delay(100);
	save_motor_data(motor[Motor1].id, 10);    
	HAL_Delay(100);
	write_motor_data(motor[Motor2].id, 10, spd_mode, 0, 0, 0); 
	HAL_Delay(100);
	save_motor_data(motor[Motor2].id, 10);   
	HAL_Delay(100);
		
//		save_pos_zero(&hfdcan1, motor[Motor1].id,SPD_MODE);	//���������
//		HAL_Delay(100);
//		save_pos_zero(&hfdcan1, motor[Motor2].id,SPD_MODE);
//		HAL_Delay(100);

	dm_motor_enable(&hfdcan1, &motor[Motor1]);     //ʹ��
	dm_motor_enable(&hfdcan1, &motor[Motor2]); 
		HAL_Delay(1000);

	HAL_TIM_Base_Start_IT(&htim3); 
	HAL_Delay(100);

//	while(BMI088_init()){;}
  // UART-based receive removed; use USB_DataReceived(...) from USB CDC receive callback

	
//	read_all_motor_data(&motor[Motor1]);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		

//		LCD_ShowFloatNum(30, 90, imu.gyro[0], 3, 3, BRRED, BLACK, 24);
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 6;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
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

#ifdef  USE_FULL_ASSERT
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
