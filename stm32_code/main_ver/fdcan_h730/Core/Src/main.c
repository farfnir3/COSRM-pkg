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
#include "fdcan.h"
#include "usart.h"
#include "gpio.h"

#include <string.h>
#include <stdio.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "my_fdcan.h"
#include "libelybot_fdcan.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
uint8_t rx_byte;

#define FRAME_MAX_LEN 256

uint8_t frame_buffer[FRAME_MAX_LEN];
uint16_t frame_index = 0;

typedef enum {
    WAIT_HEADER,
    WAIT_DATA
} FrameState;

FrameState rx_state = WAIT_HEADER;

uint16_t expected_length = 0;

// 根据协议：根据帧头返回完整帧长度
uint16_t GetFrameLengthByHeader(uint8_t header);

uint32_t tick_100ms = 0;
uint32_t tick_1000ms = 0;
uint32_t num = 0;

/* 电机相关参数初始化 */
//uint8_t data_rx[25] = {0};
uint8_t count = 1;
uint16_t data_H, data_L;
uint16_t claw_angle=0;

uint8_t motor_count = 9;  //电机数量初始化
uint16_t data[ARM_MAX_MOTORS]; 
uint16_t single_mod_data[12]; 
int16_t pos_[ARM_MAX_MOTORS] = {0};
int16_t tor_[ARM_MAX_MOTORS] = {0};

uint16_t motor_init_flag = 0; //电机初始化零位标志
uint16_t claw_connect = 1;
uint16_t claw_init_flag = 0; 
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define BUFFER_SIZE 10
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
uint8_t RX_CheckSum(uint8_t *buf, uint8_t len);
uint16_t hex2Dec(uint8_t hex);
void motor_state_printf(const int16_t* arr, uint8_t length);
void ProcessFrame(uint8_t *data_rx);
static void service_uart_rx(void);
static void service_feedback(void);

#define UART_RX_RING_SIZE 512U
#define FEEDBACK_QUERY_MS 2U
#define FEEDBACK_PUBLISH_MS 20U
#define UART_FRAME_GAP_MS 20U
static volatile uint8_t uart_rx_ring[UART_RX_RING_SIZE];
static volatile uint16_t uart_rx_head, uart_rx_tail;
static volatile uint8_t uart_rx_fault;
volatile uint32_t uart_rx_overflows, uart_rx_errors, uart_bad_frames;
volatile uint32_t command_frames, feedback_frames, feedback_incomplete;
static uint32_t uart_last_byte_tick;
static uint8_t telemetry_buffer[768];
static uint32_t telemetry_tick, feedback_health_tick;
/* 0=ready, 1=brake latch, 2=torque-off latch, 3=start/configuration lock. */
static uint8_t control_state = 3;
static uint16_t control_sequence;
static uint8_t control_result, control_dirty = 1;
static uint32_t control_status_tick;
static void apply_control(uint8_t action, uint8_t requested_count, uint16_t sequence);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retvel int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
	
#if  POS_FLAG == 1 // float
    uint32_t tick_1ms = 0;
    float pos = 0;
    float dir = 0.0001;
#define  POS_MAX  0.5f
#define  SET_POS  set_pos_float
#elif POS_FLAG == 2
    uint32_t tick_1ms = 0;
    int32_t pos = 0;
    int32_t dir = 10;
#define  POS_MAX  50000
#define  SET_POS  set_pos_int32
#elif POS_FLAG == 3
    uint32_t tick_1ms = 0;
    int32_t pos = 0;
    int32_t dir = 1;
#define  POS_MAX  5000
#define  SET_POS  set_pos_int16
#endif

#ifdef POS_REZERO
    uint32_t motor_pos_rezero_num = 0;
#endif

#ifdef MOTOR_STOP
    uint32_t motor_stop_num = 0;
#endif

#ifdef MOTOR_BRAKE
    uint32_t motor_brake_num = 0;
#endif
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
		MX_FDCAN1_Init();
		MX_USART1_UART_Init();
		MX_USART2_UART_Init();
		/* CAN2/3 are unused; their original RAM overlaps CAN1. */

		/* USER CODE BEGIN 2 */
		fdcan_filter_init(&hfdcan1);


		
		
	
		/* USER CODE END 2 */
		/* Infinite loop */
		/* USER CODE BEGIN WHILE */
		//printf("此工程引脚配置适用于高擎主控板 v1.4 及以上版本\r\n");
		//printf("motors' data output\r\n");
		HAL_UART_Receive_IT(&huart1, &rx_byte, 1);  //中断接受开启
		//HAL_UART_Transmit(&huart1, data_rx, 2*motor_count+2, 0xFFFF);    //此处给电机位置初始化
		
		if (motor_init_flag){
				set_many_pos_int16(&hfdcan1, 3400, 3400, 3400, 3400, 3400, 3400, 3400, 3400,  5000);
				set_claw(&hfdcan1, 5, 0x5f);
		}
		if (motor_init_flag || claw_init_flag) HAL_Delay(5000);
		if (claw_init_flag){
				set_claw(&hfdcan1, 5, 0x1f);		
		}
		printf("----Enter main loop----");
    while (1)
    {
    /* USER CODE END WHILE */		
    /* USER CODE BEGIN 3 */
        service_uart_rx();
        service_feedback();

			if (HAL_GetTick() - tick_1000ms >= 1000)
			{
				tick_1000ms = HAL_GetTick();
				HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
				//printf("AAA\r\n");
			}
    }//while循环结尾
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retvel None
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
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
  * @retvel None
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
  * @retvel None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
    /* User can add his own implementation to report the file name and line number,
       ex: printf("Wrong parameters velue: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/* 中断接收及处理 */
/* ISR only enqueues bytes. No printf, FDCAN or blocking work here. */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        uint16_t next = (uart_rx_head + 1U) % UART_RX_RING_SIZE;
        if (next != uart_rx_tail && !uart_rx_fault) {
            uart_rx_ring[uart_rx_head] = rx_byte;
            __DMB();
            uart_rx_head = next;
        } else {
            uart_rx_fault = 1;
            uart_rx_overflows++;
        }
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        uart_rx_errors++;
        uart_rx_fault = 1;
        /* HAL ends RX on ORE before invoking this callback. */
        if (huart->RxState == HAL_UART_STATE_READY)
            HAL_UART_Receive_IT(huart, &rx_byte, 1);
    }
}

static void service_uart_rx(void)
{
    uint32_t now = HAL_GetTick();
    if (uart_rx_fault) {
        uint32_t irq = __get_PRIMASK();
        __disable_irq();
        uart_rx_tail = uart_rx_head;
        uart_rx_fault = 0;
        __set_PRIMASK(irq);
        frame_index = 0;
        rx_state = WAIT_HEADER;
    }
    if (rx_state == WAIT_DATA && uart_rx_head == uart_rx_tail &&
        (uint32_t)(now - uart_last_byte_tick) > UART_FRAME_GAP_MS) {
        frame_index = 0;
        rx_state = WAIT_HEADER;
        uart_bad_frames++;
    }
    /* At most one complete command per pass, so feedback remains serviced. */
    while (uart_rx_head != uart_rx_tail) {
        uint8_t byte = uart_rx_ring[uart_rx_tail];
        uart_rx_tail = (uart_rx_tail + 1U) % UART_RX_RING_SIZE;
        uart_last_byte_tick = now;
        if (rx_state == WAIT_HEADER) {
            expected_length = GetFrameLengthByHeader(byte);
            if (!expected_length || expected_length > FRAME_MAX_LEN) continue;
            frame_index = 0;
            rx_state = WAIT_DATA;
        }
        frame_buffer[frame_index++] = byte;
        if (frame_index == expected_length) {
            ProcessFrame(frame_buffer);
            frame_index = 0;
            rx_state = WAIT_HEADER;
            break;
        }
    }
}

static void service_feedback(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t all = (1UL << motor_count) - 1UL;
    if ((uint32_t)(now - tick_100ms) >= FEEDBACK_QUERY_MS) {
        tick_100ms = now;
        if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 10U) {
            read_motor_state_int16(&hfdcan1, count);
            if (++count > motor_count) count = 1;
        }
    }
    if ((uint32_t)(now - feedback_health_tick) >= 1000U) {
        feedback_health_tick = now;
        if ((motor_feedback_mask & all) != all) feedback_incomplete++;
    }
    if (huart1.gState != HAL_UART_STATE_READY) return;
    uint8_t publish = (uint32_t)(now - telemetry_tick) >= FEEDBACK_PUBLISH_MS &&
                      (motor_feedback_mask & all) == all;
    if (!publish && !control_dirty && (uint32_t)(now-control_status_tick) < 100U) return;
    int n = snprintf((char *)telemetry_buffer, sizeof(telemetry_buffer),
                     "Control:[1,%u,%u,%u,%u]\n", (unsigned)motor_count,
                     (unsigned)control_state, (unsigned)control_sequence, (unsigned)control_result);
    if (publish) {
        uint32_t irq = __get_PRIMASK();
        __disable_irq();
        for (uint8_t i = 0; i < motor_count; ++i) {
            pos_[i] = motor_positions[i]; tor_[i] = motor_torques[i];
        }
        motor_feedback_mask = 0;
        __set_PRIMASK(irq);
        n += snprintf((char *)telemetry_buffer+n, sizeof(telemetry_buffer)-n, "Position:[");
        for (uint8_t i = 0; i < motor_count; ++i)
            n += snprintf((char *)telemetry_buffer+n, sizeof(telemetry_buffer)-n,
                          i ? ", %d" : "%d", (int)pos_[i]);
        n += snprintf((char *)telemetry_buffer+n, sizeof(telemetry_buffer)-n, "]\nTorque:[");
        for (uint8_t i = 0; i < motor_count; ++i)
            n += snprintf((char *)telemetry_buffer+n, sizeof(telemetry_buffer)-n,
                          i ? ", %d" : "%d", (int)tor_[i]);
        n += snprintf((char *)telemetry_buffer+n, sizeof(telemetry_buffer)-n, "]\n");
    }
    if (HAL_UART_Transmit_IT(&huart1, telemetry_buffer, (uint16_t)n) == HAL_OK) {
        control_dirty = 0; control_status_tick = now;
        if (publish) { feedback_frames++; telemetry_tick = now; }
    }
}

static void apply_control(uint8_t action, uint8_t requested_count, uint16_t sequence)
{
    control_sequence = sequence; control_result = 0; control_dirty = 1;
    if (action > 3 || requested_count < 1 || requested_count > ARM_MAX_MOTORS) {
        control_result = 1; return;
    }
    if (action == 0) {
        if (control_state == 0) { control_result = 2; return; }
        motor_count = requested_count; count = 1;
        uint32_t irq = __get_PRIMASK(); __disable_irq();
        motor_feedback_mask = 0; __set_PRIMASK(irq);
        control_state = 3;
    } else if (action == 1 || action == 2) {
        control_state = action; /* Latch BEFORE sending any motor command. */
        uint32_t errors = fdcan_tx_errors;
        for (uint8_t i = 1; i <= motor_count; ++i) {
            if (action == 1) set_motor_brake(&hfdcan1, i);
            else set_motor_stop(&hfdcan1, i);
        }
        if (fdcan_tx_errors != errors) control_result = 3;
    } else {
        if (requested_count != motor_count) { control_result = 1; return; }
        control_state = 0; /* Unlock only; never send a target or replay a command. */
    }
    uint32_t irq = __get_PRIMASK(); __disable_irq();
    uart_rx_tail = uart_rx_head; __set_PRIMASK(irq);
}

uint16_t GetFrameLengthByHeader(uint8_t header) //获取帧长度
{
    switch(header)
    {
        case 0x01: return 2*motor_count+2;  // header + int16_data*count + checksum
        case 0x05: return 6;                // action, count, sequence16, checksum
        case 0x02: return 2;                // header + type
        case 0x03: return 7;                // header + module_num + int16_data*2 + checksum
				case 0x04: return 4;								// header + int16_data + checksum
				case 0xff: return 2;								// header + shutdown_num
        default: return 0;   // 无效帧头
    }
}

void ProcessFrame(uint8_t *frame)
{
    uint8_t header = frame[0];
    uint16_t length = GetFrameLengthByHeader(header);
    if (header == 0x01 || header == 0x03 || header == 0x04 || header == 0x05) {
        if (RX_CheckSum(frame, (uint8_t)length) != 0) {
            uart_bad_frames++;
            return;
        }
    }
    if (header == 0x05) {
        apply_control(frame[1], frame[2], ((uint16_t)frame[3] << 8) | frame[4]);
        return;
    }
    if ((header == 0x01 || header == 0x03 || header == 0x04) && control_state != 0) return;
    if (header == 0x01) {
        for (uint8_t i = 0; i < motor_count; ++i) {
            data[i] = ((uint16_t)frame[2*i+1] << 8) | frame[2*i+2];
            if (data[i] > 10000U) { uart_bad_frames++; return; }
        }
        set_positions_count(&hfdcan1, data, motor_count);
        command_frames++;
    } else if (header == 0x03) {
        uint8_t module = frame[1];
        uint16_t a = ((uint16_t)frame[2] << 8) | frame[3];
        uint16_t b = ((uint16_t)frame[4] << 8) | frame[5];
        if (module < 1 || module > 5 || 2*module-1 > motor_count ||
            (module < 5 && 2*module > motor_count) || a > 10000U ||
            b > (module == 5 ? 255U : 10000U)) { uart_bad_frames++; return; }
        set_pos_int16(&hfdcan1, 2*module-1, a);
        if (module == 5) set_claw(&hfdcan1, 5, b & 0xff);
        else set_pos_int16(&hfdcan1, 2*module, b);
        command_frames++;
    } else if (header == 0x04) {
        uint16_t angle = ((uint16_t)frame[1] << 8) | frame[2];
        if (angle > 255U) { uart_bad_frames++; return; }
        set_claw(&hfdcan1, 5, angle & 0xff);
        command_frames++;
    } else if (header == 0xff) {
        /* Legacy shutdown is torque-off, now latched for the configured arm. */
        apply_control(2, motor_count, control_sequence);
    } else if (header == 0x02) {
        /* Regular nonblocking telemetry carries the same state. */
        telemetry_tick = HAL_GetTick() - FEEDBACK_PUBLISH_MS;
    }
}

/* checksum计算 */
uint8_t RX_CheckSum(uint8_t *buf, uint8_t len) //buf为接受报文，len为报文长度
{ 
    uint8_t i, ret = 0;
    for(i=0; i<len; i++)
    {
        ret += buf[i];
    }
    ret = ret;
    return (ret+1) & 0xff;
}

/* 16进制转10进制 */
uint16_t hex2Dec(uint8_t hex)
{
		int sum=0,mul=1;
		int i,r;
		int count=0;
		do{r=hex%16;
				for(i=0;i<count;i++)
				mul*=16;
				mul*=r;
				sum+=mul;
				mul=1;
				count++; 
	 }while(hex/=16);
		return sum;
}

/* 电机状态输出 */
void motor_state_printf(const int16_t* arr, uint8_t length) {
    printf("[");
    for (uint8_t i = 0; i < length; i++) {
        printf(i == 0 ? "%d" : ", %d", arr[i]); // 首个元素不加逗号，后续加
    }
    printf("]\n");
}

