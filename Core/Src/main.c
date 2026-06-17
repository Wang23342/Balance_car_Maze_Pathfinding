/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "IIC.h"
#include "inv_mpu.h"
#include "inv_mpu_dmp_motion_driver.h"
#include "mpu6050.h"
#include "stdio.h"
#include "motor.h"
#include "encoder.h"
#include "pid.h"
#include "follow.h"
#include "map.h"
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
//extern float pitch;
//extern float roll;
//extern float yaw;
//extern short gyrox,gyroy,gyroz;
//int a;//测试值
//int b;//测试值


int INFRARED_L2,INFRARED_L1,INFRARED_M,INFRARED_R1,INFRARED_R2;
int ENCODER_COUNT_A;
int ENCODER_COUNT_B;
uint8_t display_buf[20];
uint32_t sys_tick;
extern uint8_t rx_buf[2];
extern int Speed_Left;
extern int Speed_Right;
extern int i;

extern int Intersection;
extern int cornertype;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void Read(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_I2C1_Init();
  MX_USART3_UART_Init();
  MX_TIM4_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  MPU_Init();
  mpu_dmp_init();
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
  HAL_TIM_PWM_Start(&htim4,TIM_CHANNEL_3);//PWMA(PB8)
  HAL_TIM_PWM_Start(&htim4,TIM_CHANNEL_4);//PWMB(PB9)
  HAL_TIM_Encoder_Start(&htim2,TIM_CHANNEL_ALL);//编码器1
  HAL_TIM_Encoder_Start(&htim3,TIM_CHANNEL_ALL);//编码器2
  HAL_UART_Receive_IT(&huart3,rx_buf,1);//接收huart3的数据，保存在rx_buf中，一次接收1个数据（进入中断）
//  HAL_TIM_Base_Start_IT(&htim1);//开启定时器1的中断
  Load(0,0);//-7200~7200
  ENCODER_COUNT_A=0;
  ENCODER_COUNT_B=0;
  /*下为控制参数*/
//  Intersection=0;
//  cornertype=100;
  //i=0;
  //HAL_UART_Receive_IT(&huart3,rx_buf,1);//串口接收到1个字节就进入中断，并且将接收的放入rx_buf
  //HAL_UART_Transmit(&huart3,"Hello World!\r\n",13,1000);
  
//  a=10;
//  b=10;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
//  HAL_Delay(5000);
  turn_OK=0;
  Turninit(100);                   //转向初始化 原快速56 慢速28
//  while (1)
//  {
/*test buzzer*/
	 //buzzer_FLAG1=1;
	 start_point();
	 while(1)
	 {
		 Movement=0;
		 Mid_Angle=-2;
		 if(HAL_GPIO_ReadPin(GPIOA,GPIO_KEY_Pin)==0)
		 {
			break;
		 }
	 }
	 while(1)
	 {
	 task1();
		 if(cornertype==6)
		 {
			Intersection = 0;
			break;
		 }
	 }
	 point[1].no=1;
	 gogocalculate();//计算返回的gogo数组,0: 直行; 1 : 右转; 2 : 掉头; 3 : 左转; 7 : 结束标记
     get_return_dir();//计算转向的相对方向
	 //这里改成按键控制
	 /**/
	 MOTORTYPE=STOP;
	 stopnow(-500);//路口急停1000,负后正前
	 HAL_Delay(2000);
	 MOTORTYPE=Uturn;//左转180度
	 current_status_update();
     while (1) 
     {
		if(turn_OK==1){
			break;
		}
     }     
	 current_status_update();
	 MOTORTYPE=GO;
	 HAL_Delay(1500);//这一段是不计入路口判定的
	 Intersection=0;
	 MOTORTYPE=GO;
	 /**/
//	 while(1){
//		MOTORTYPE=STOP;
//		Movement=0;
//		Mid_Angle=-2;
//		if(HAL_GPIO_ReadPin(GPIOA,GPIO_KEY_Pin)==0)
//		{
//			break;
//		}
//	 }
	 while(1){
		task2();
	 }
	/*红外状态*/
//		sprintf((char*)display_buf,"Vertical_out:%d\n",(int)Vertical_out);
//		HAL_UART_Transmit_IT(&huart3,display_buf,sizeof(display_buf));
//		sprintf((char*)display_buf,"Velocity_out:%d\n",(int)Velocity_out);//turn_OK
//		HAL_UART_Transmit_IT(&huart3,display_buf,sizeof(display_buf));//Encoder_S
//		sprintf((char*)display_buf,"Turn_out:%d\n",(int)Turn_out);
//		HAL_UART_Transmit_IT(&huart3,display_buf,sizeof(display_buf));


//	  sprintf((char*)display_buf,"Intersection:%d\n",(int)Intersection);
//	  HAL_UART_Transmit_IT(&huart3,display_buf,sizeof(display_buf));
	  
//	  HAL_Delay(100);
//	  MPU_Get_Gyroscope(&gyrox,&gyroy,&gyroz);
//	  sprintf((char*)display_buf,"gyrox:%.1f",(float)gyrox);
//	  HAL_UART_Transmit(&huart3,display_buf,sizeof(display_buf),1000);
	  
	  //蓝牙发送roll
//	  sprintf((char*)display_buf,"roll:%.2f",roll);
//	  HAL_UART_Transmit(&huart3,display_buf,sizeof(display_buf),1000);
	 
	 
//	 while(1)
//	 {
//		 Movement=0;
//		 Mid_Angle=-2;
//		 if(HAL_GPIO_ReadPin(GPIOA,GPIO_KEY_Pin)==0)
//		 {
//			break;
//		 }
//	 }
//	 while(1)
//	 {
//		Mid_Angle=-3;
//		Movement=-50;
//	 }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
//  }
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
void Read(void)
{
	if(uwTick-sys_tick<10)
		return;
	sys_tick=uwTick;
	//10ms(uwTick 1ms递增)
	ENCODER_COUNT_A=Read_Speed(&htim2);
	ENCODER_COUNT_B=Read_Speed(&htim3);
	//这里正负可能要取反
}

//void buzzer_100ms(void)
//{
//	HAL_GPIO_WritePin(GPIOA,BUZZER_Pin,GPIO_PIN_SET);//buzzer
//	HAL_Delay(100);
//	HAL_GPIO_WritePin(GPIOA,BUZZER_Pin,GPIO_PIN_RESET);//buzzer
//}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)//中断处理函数，pid控制
{

	if(GPIO_Pin==GPIO_PIN_14){
		INFRARED_R2=HAL_GPIO_ReadPin(GPIOB,INFRARED_1_Pin);
		INFRARED_R1=HAL_GPIO_ReadPin(GPIOB,INFRARED_2_Pin);
		INFRARED_M=HAL_GPIO_ReadPin(GPIOB,INFRARED_3_Pin);
		INFRARED_L1=HAL_GPIO_ReadPin(GPIOB,INFRARED_4_Pin);
		INFRARED_L2=HAL_GPIO_ReadPin(GPIOB,INFRARED_5_Pin);
		Control();//pid控制
		//Vertical_out,Velocity_out,Turn_out，MOTORTYPE，cornertype,Encoder_S
//		sprintf((char*)display_buf,"cornertype:%d\n",cornertype);
//		HAL_UART_Transmit_IT(&huart3,display_buf,sizeof(display_buf));
//		sprintf((char*)display_buf,"M1:%f.1\n",Mid_Angle);
//		HAL_UART_Transmit_IT(&huart3,display_buf,sizeof(display_buf));
//		sprintf((char*)display_buf,"T_S:%d,E_S:%d\n",Target_Speed,Encoder_S);
//		HAL_UART_Transmit_IT(&huart3,display_buf,sizeof(display_buf));
//		sprintf((char*)display_buf,"Speed_Left:%d\n",Speed_Left);
//		HAL_UART_Transmit_IT(&huart3,display_buf,sizeof(display_buf));
//		sprintf((char*)display_buf,"Speed_Right:%d\n",Speed_Right);
//		HAL_UART_Transmit_IT(&huart3,display_buf,sizeof(display_buf));
	}

//	if(GPIO_Pin==SPEEDA1_EXTI_Pin){
//		if(HAL_GPIO_ReadPin(GPIOB,SPEEDA2_Pin)){
//			ENCODER_COUNT_A++;
//		}else{
//			ENCODER_COUNT_A--;
//		}
//	}

//	if(GPIO_Pin==SPEEDB1_EXTI_Pin){
//		if(HAL_GPIO_ReadPin(GPIOB,SPEEDB2_Pin)){
//			ENCODER_COUNT_B--;
//		}else{
//			ENCODER_COUNT_B++;
//		}
//	}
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
