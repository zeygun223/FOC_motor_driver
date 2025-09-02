/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.h
 * @brief          : Header for main.c file.
 *                   This file contains the common defines of the application.
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdlib.h>
#include <stdbool.h>
#include <arm_math.h>
#define CAN_ID_BRAKE 0x123  // Gelen fren verisinin CAN ID’si   değiştirilicek

//ACS 759 İÇİN
#define VREF        3.3f               // ADC referans voltajı
#define ADC_RES     4096.0f            // 12-bit ADC için (0-4095)
#define ACS_DUYARLILIK    0.026f         // 26 mV / A
#define ACS_SIFIRDA_VOLT  1.65f
#define MAX_AKIM 50.0f
#define PH_CURRENT_MAX 20000
#define FAZ_MAX_A 20 //Amper

#define PI 3.14159265358979f
//her nerdeysen orası benim cennetim
#define GAZPEDALI_ADC_DİZİ_SIRASI 4 // adcData[] dizisinin 4. indeksinde
#define GAZPEDALIBOSTA 1100 //eski değer 975  tampon olsun diye -20
#define GAZPEDALIMAX 4095 //eski değer 4095

extern void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim); //ne olduğunu bilmiyorum
void UserSysTickHandler(void);

#define TRIGGER_OFFSET_ADC 50
#define TRIGGER_VARSAYILAN 1010
#define _T  2000 //2028
#define TRIGGER_ST 1500
#define ST_ORTA_DEGER 1023

#define iabs(x) (((x) >= 0)?(x):-(x))
#define sign(x) (((x) >= 0)?(1):(-1))

#define _U_MAX  20000L

// Square Root of 3
#define _SQRT3  28  //1.73205081*16

// parameters for speed calculation
#define TEKERLEK_CEVRESI 1664 // 690 for original M365 motor mm cinsinden
#define GEAR_RATIO 1 // 15 for original M365 motor motor 1 tur döndüğünde tekerlek de birebir 1 tur dönüyor

// ADC channel to measure the battery voltage
#define ADC_VOLTAGE 3

// maximum currents in mA
#define MAX_BATARYA_AKIM 20000

#define VBUS 66.0f

#define P_FACTOR_I_Q 3.345e-3f//100 6 7
#define I_FACTOR_I_Q 1.115e-4f //2 4000
#define P_FACTOR_I_D 100 //100
#define I_FACTOR_I_D 10 //10

typedef struct {
	uint16_t *pins; // The external interrupt/event controller consists of 19 edge detector lines used to generate
	GPIO_TypeDef **ports;
} PinsConfig_t;

typedef struct {
	PinsConfig_t motor;
	PinsConfig_t user;
	void (*user_exti_callback)(uint32_t *exti_pins);
} ExtiConfig_t;

typedef struct {
	PinsConfig_t motor;
	PinsConfig_t user;
} ADCConfig_t;

typedef struct {
	ExtiConfig_t exti; // EXTI interrupt configurations. There are 3 EXTI used by the motor to read motor hall sensors but user can use other pins and have a callback
	ADCConfig_t adc; // ADC configurations. There are 3 ADCs used by the motor to read motor phase currents but user can use other ADC pins and have later read their data
} MotorConfig_t;

typedef struct {
	float i_q_gaz_pedali;
	q31_t i_q_gaz_pedali_q31;
	int16_t phase_current_limit;
	int8_t max_hız;
	bool fren;
	uint32_t adcData[16]; // 0, 1, 2 pozisyon 3 batarya 4 gaz
} MotorStatePublic_t; //kullanıcıdan gelen verileri güncellemek için


void motor_init(MotorConfig_t *motorConfig,
		MotorStatePublic_t *motorStatePublic);
void motor_açık_çevrim_kalibrasyon();
void motor_slow_loop(MotorStatePublic_t *p_MotorStatePublic);
void motor_disable_pwm();

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define SD1_Pin GPIO_PIN_2
#define SD1_GPIO_Port GPIOE
#define SD2_Pin GPIO_PIN_3
#define SD2_GPIO_Port GPIOE
#define SD3_Pin GPIO_PIN_4
#define SD3_GPIO_Port GPIOE
#define MOTOR_PHASE_CURRENT_A_Pin GPIO_PIN_0
#define MOTOR_PHASE_CURRENT_A_GPIO_Port GPIOA
#define MOTOR_PHASE_CURRENT_B_Pin GPIO_PIN_1
#define MOTOR_PHASE_CURRENT_B_GPIO_Port GPIOA
#define MOTOR_PHASE_CURRENT_C_Pin GPIO_PIN_2
#define MOTOR_PHASE_CURRENT_C_GPIO_Port GPIOA
#define GAZ_PEDALI_Pin GPIO_PIN_5
#define GAZ_PEDALI_GPIO_Port GPIOA
#define T_CKS_Pin GPIO_PIN_15
#define T_CKS_GPIO_Port GPIOA
#define HALL_3_Pin GPIO_PIN_4
#define HALL_3_GPIO_Port GPIOB
#define HALL_3_EXTI_IRQn EXTI4_IRQn
#define HALL_2_Pin GPIO_PIN_5
#define HALL_2_GPIO_Port GPIOB
#define HALL_2_EXTI_IRQn EXTI9_5_IRQn
#define HALL_1_Pin GPIO_PIN_6
#define HALL_1_GPIO_Port GPIOB
#define HALL_1_EXTI_IRQn EXTI9_5_IRQn

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
