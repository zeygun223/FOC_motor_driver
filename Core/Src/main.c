/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : shape of my heart
  * @brief          : Zeynep Güneş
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
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdbool.h>
#include <arm_math.h>
#include "utils.h"
#include <arm_common_tables.h>
#include "arm_const_structs.h"
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

MotorStatePublic_t MSPublic;
MotorStatePublic_t* p_MotorStatePublic;

typedef struct
{
  uint32_t i_d;
  uint32_t i_q;
  uint32_t i_q_setpoint;
  uint32_t i_d_setpoint;
  uint32_t u_d;
  uint32_t u_q;
  bool fren;
  bool motor_durumu; // true-> motor açık çevrimde kalibrasyonu false-> normal çalışma ve hareketsiz durum
} MotorState_t;
MotorState_t MS;

typedef struct
{
  int32_t gain_p;
  int32_t gain_i;
  int32_t limit_i;
  int32_t limit_output;
  int32_t recent_value;
  int32_t setpoint;
  int32_t integral_part;
  int32_t max_step;
  float_t out; //int32_t
  int8_t shift;
} PI_control_t;

MotorConfig_t* p_MotorConfig;
MotorConfig_t motorConfig;

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;

CAN_HandleTypeDef hcan1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */


uint16_t ham_faz_akimi_1;
uint16_t ham_faz_akimi_2;

q31_t faz1_akimi;
q31_t faz2_akimi;
uint8_t hall_toplam_durum = 0;
q31_t son_rotor_durum;
float32_t rad_son_rotor_durum;
float32_t nor_son_rotor_durum;
q31_t hall_rotor_durum;

// rotor angle scaled from degree to q31 for arm_math. -180°-->-2^31, 0°-->0, +180°-->+2^31 read in from EEPROM
q31_t Hall_13 = 0;
q31_t Hall_32 = 0;
q31_t Hall_26 = 0;
q31_t Hall_64 = 0;
q31_t Hall_51 = 0;
q31_t Hall_45 = 0;

const q31_t deg_30 = 357913941;

uint16_t switchtime[3]; //A,B ve C fazlarının PWM darbesi
char char_eski_faz_okuma_durumu = 1;
int8_t i8_vites = 1; //for temporaribly reverse direction
q31_t q31_u_q_temp = 0;
q31_t q31_u_d_temp = 0;

//Rotor angle scaled from degree to q31 for arm_math. -180°-->-2^31, 0°-->0, +180°-->+2^31
const q31_t DEG_0 = 0;
const q31_t DEG_plus60 = 715827883;
const q31_t DEG_plus120 = 1431655765;
const q31_t DEG_plus180 = 2147483647;
const q31_t DEG_minus60 = -715827883;
const q31_t DEG_minus120 = -1431655765;

uint16_t ui16_reg_adc_value;
uint32_t ui32_reg_adc_value_filter;
// structs for PI_control
PI_control_t PI_iq;
PI_control_t PI_id;

q31_t q31_i_q_fil = 0;
q31_t q31_i_d_fil = 0;

float32_t i_q_fil = 0;
float32_t i_d_fil = 0;

uint8_t hall_durum = 0;
uint8_t hall_gecmis_durum = 0;
int16_t hall_donus_yonu = 1;
int8_t son_rotor_yonu = 1;
volatile uint32_t systick_sayacı = 0;
//static uint32_t systick_sayacı_eski = 0;
uint16_t debug_ccr4;
bool hall1_durum;
bool hall2_durum;
bool hall3_durum;

uint16_t tim2_ticks;

bool pedal_tetiklendi = false;
bool pedal_serbest_birakildi = true;

uint16_t pedal_esigi = GAZPEDALIBOSTA +((GAZPEDALIMAX - GAZPEDALIBOSTA) >> 1);
bool pwm = false;
static uint32_t sayac;

volatile bool kalibrasyon_modu = false;
volatile bool foc;

//ACS 759
uint16_t adc_deger = 0;             // ADC okunan değer
float adc_volt = 0.0f;             // ADC gerilimi
float akim = 0.0f;                 // Hesaplanan akım (Amper)

uint32_t anlik_pedal_degeri;
long int Q31_SCALE = 2147483647;
q31_t  anlik_pedal_degeri_q31;
float acik_cevrim_i_q;

float normalize_recent;
float normalize_setpoint;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_CAN1_Init(void);
static void MX_ADC2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

  static inline void pwm_kapalı(void) //fiziksel olarak PWM sinyallerini çıkıştan keser
  {
   CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
   pwm = false;
   HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, 1);  //SD pinini kapat
   HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, 1);
   HAL_GPIO_WritePin(GPIOE, GPIO_PIN_2, 1);
  }

  static inline void pwm_açık(void) //fiziksel olarak PWM sinyallerini çıkışa verir
  {
    SET_BIT(TIM1->BDTR, TIM_BDTR_MOE);
    pwm = true;
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, 0); //SD pinini aç
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, 0);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_2, 0);
  }

  static inline bool pwm_durum(void) //Pwm sinyallerinin çalışıp çalışmadığını kontrol eder
  {
    return READ_BIT(TIM1->BDTR, TIM_BDTR_MOE);
  }

  void motor_pwm_kapalı(void) //fiziksel olarak PWM sinyallerini çıkıştan keser
   {
     CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
   }
void UserSysTickHandler(void)
{
   //while döngüsünde olmadığı için %10 yeterli
  systick_sayacı++;
  sayac++;
  // her 10 ms de fonksiyonu çağırır
  if ((sayac % 10) == 0) {
    motor_slow_loop(&MSPublic);
  }
}
// Q31 türünde sin/cos hesaplar (CMSIS-DSP olmadan)   bu sıkıntı olabilir normalize edilmemiş olabilir
   void q31_sin_cos(q31_t angle_q31, q31_t *sin_val, q31_t *cos_val)
   {
       float angle_rad = ((float)angle_q31 / 2147483648.0f) * PI;

       float sin_f = sinf(angle_rad);
       float cos_f = cosf(angle_rad);

       *sin_val = (q31_t)(sin_f * 2147483647.0f);
       *cos_val = (q31_t)(cos_f * 2147483647.0f);
   }

void init_motor()
{
 // Hall sensörleri için
  static GPIO_TypeDef* motor_exti_ports[] =
  {
    HALL_1_GPIO_Port,
    HALL_2_GPIO_Port,
    HALL_3_GPIO_Port,
    NULL
  };
  static uint16_t motor_exti_pins[] =
  {
    HALL_1_Pin,
    HALL_2_Pin,
    HALL_3_Pin
  };
  // motor fazlarının akımlarının ADC okuması için
  static GPIO_TypeDef* motor_adc_ports[] =
  {
    MOTOR_PHASE_CURRENT_A_GPIO_Port,
    MOTOR_PHASE_CURRENT_B_GPIO_Port,
	MOTOR_PHASE_CURRENT_C_GPIO_Port,
    NULL
  };
  static uint16_t motor_adc_pins[] =
  {
    MOTOR_PHASE_CURRENT_A_Pin,
    MOTOR_PHASE_CURRENT_B_Pin,
    MOTOR_PHASE_CURRENT_C_Pin,
  };

  // set the ADC pins used by the user application
  static GPIO_TypeDef* user_adc_ports[] =
  {
	GAZ_PEDALI_GPIO_Port,
    NULL
  };
  static uint16_t user_adc_pins[] =
  {
    GAZ_PEDALI_Pin
  };

  static MotorConfig_t motor_config;
  // EXTI pins
  motor_config.exti.motor.pins = motor_exti_pins;
  motor_config.exti.motor.ports = motor_exti_ports;

  // ADC pins
  motor_config.adc.motor.pins = motor_adc_pins;
  motor_config.adc.motor.ports = motor_adc_ports;
  motor_config.adc.user.pins = user_adc_pins;
  motor_config.adc.user.ports = user_adc_ports;

//değerler motorun başlangıç durumu ve çalışma sınırını belirler
  MSPublic.fren = false;     //fren aktif mi
  MSPublic.i_q_gaz_pedali = 0; // İstenen tork akımı başlangıçta sıfır

  motor_init(&motor_config, &MSPublic);
}

    void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
      {
        CAN_RxHeaderTypeDef rxHeader;
        uint8_t rxData[8];

        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rxHeader, rxData) != HAL_OK)
          return; // Hata oluşursa çık

        // Fren mesajını kontrol et
        if (rxHeader.StdId == CAN_ID_BRAKE && rxHeader.DLC >= 1)
        {
          if (rxData[0] == 1){
       	   MSPublic.fren = true;  // Fren aktif     //ms mi olucak?
          }
          else{
       	   MSPublic.fren = false; // Fren devre dışı
          }
        }
        // Vites mesajı (aynı mesajın 2. byte'ında olduğunu varsayalım)
           if (rxHeader.StdId == CAN_ID_BRAKE && rxHeader.DLC >= 2){
               if (rxData[1] == 0x00)
                   i8_vites = 1;   // İleri
               else if (rxData[1] == 0x01)
                   i8_vites = -1;  // Geri
           }
      }
   void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) //hall sensörlerinden gelen sinyalleri işlemek ve motorun rotor pozisyonunu belirlemek için
   {
    hall1_durum = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6);
    hall2_durum = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5);
    hall3_durum = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4);

   /*Bit 2    Bit 1    Bit 0
     hall3    hall2    hall1 */
    hall_durum = hall1_durum | (hall2_durum << 1) | (hall3_durum << 2);

   //HALL durumu değişmemişse fonksiyondan erken çıkış yap
   if (hall_durum == hall_gecmis_durum)
     return;

   hall_toplam_durum  = hall_gecmis_durum * 10 + hall_durum;

     if (MS.motor_durumu == false)
     {
    	 hall_gecmis_durum = hall_durum;
     }

      switch (hall_toplam_durum)
       {
         // ileri
         case 64:
           hall_rotor_durum = Hall_64;
           son_rotor_yonu = -hall_donus_yonu;
           break;

         case 45:
        	 hall_rotor_durum = Hall_45;
        	 son_rotor_yonu = -hall_donus_yonu;
           break;

         case 51:
        	 hall_rotor_durum = Hall_51;
        	 son_rotor_yonu = -hall_donus_yonu;
           break;

         case 13:
        	 hall_rotor_durum = Hall_13;
        	 son_rotor_yonu = -hall_donus_yonu;
           break;

         case 32:
        	 hall_rotor_durum = Hall_32;
        	 son_rotor_yonu = -hall_donus_yonu;
           break;

         case 26:
        	 hall_rotor_durum = Hall_26;
        	 son_rotor_yonu = -hall_donus_yonu;
           break;

         // geri
         case 46:
        	 hall_rotor_durum = Hall_64;
        	 son_rotor_yonu = hall_donus_yonu;
           break;

         case 62:
        	 hall_rotor_durum = Hall_26;
        	 son_rotor_yonu = hall_donus_yonu;
           break;

         case 23:
        	 hall_rotor_durum = Hall_32;
        	 son_rotor_yonu = hall_donus_yonu;
           break;

         case 31:
        	 hall_rotor_durum = Hall_13;
        	 son_rotor_yonu = hall_donus_yonu;
           break;

         case 15:
        	 hall_rotor_durum = Hall_51;
        	 son_rotor_yonu = hall_donus_yonu;
           break;

         case 54:
        	 hall_rotor_durum = Hall_45;
        	 son_rotor_yonu = hall_donus_yonu;
           break;
       }
   }

   void hareketsiz_durum()   // motor hareketsizken ilk durumu hall sensörlerinden okuma
   {
     HAL_GPIO_EXTI_Callback(HALL_1_Pin); //içine hangi değişkeni yazarsan yaz üç hall pinini de birlikte okuyor

     switch (hall_durum)
     {
       //ileri adım
       case 2:
    	   hall_rotor_durum = Hall_32;
         break;

       case 6:
    	   hall_rotor_durum = Hall_26;
         break;

       case 4:
    	   hall_rotor_durum = Hall_64;
         break;

       case 5:
    	   hall_rotor_durum = Hall_45;
         break;

       case 1:
    	   hall_rotor_durum = Hall_51;
         break;

       case 3:
    	   hall_rotor_durum = Hall_13;
         break;
       }

     son_rotor_durum = hall_rotor_durum;
   }

   void motor_açık_çevrim_kalibrasyon() //Hall sensörlerinin motor şaftı dönerken hangi açıya karşılık geldiğini otomatik ölçmek ve kaydetmek
   {
	 kalibrasyon_modu = true;
     pwm_açık();
     MS.motor_durumu = true;
     son_rotor_durum = 1 << 31;  //rotorun başlangıç pozisyonunu +180 e ayarlıyor
     hall_donus_yonu = 1; // resetle
    MS.i_d_setpoint = 0; // 2000mA  200 300 e çıkabilirsin çalışmazsa
  //  acik_cevrim_i_q = 1000; //2A geçiyor
    MS.i_q_setpoint = 2000;    //(q31_t)((acik_cevrim_i_q /20000)*Q31_SCALE); //Bu noktada tork üretimi istenmez, çünkü rotor sadece sabit hızla döndürülür. bakman gerek**********
/*evini başına yar yar yıkarda giderim
    elimi salladım değdi bir keder */
     HAL_Delay(5);

     for (uint32_t i = 0; i < 1080; i++)      //motoru 3 tur döndürmek için 360*3
     {
    	 son_rotor_durum += 11930465; //  her turda 1 = 2^32/360 = 11930465 döndürüyor
       HAL_Delay(5);

       if (hall_gecmis_durum != hall_durum)
       {
          switch (hall_toplam_durum )
          {
            // ileri
            case 64:
              Hall_64 = son_rotor_durum;
              break;

            case 45:
              Hall_45 = son_rotor_durum;
              break;

            case 51:
              Hall_51 = son_rotor_durum;
              break;

            case 13:
              Hall_13 = son_rotor_durum;
              break;

            case 32:
              Hall_32 = son_rotor_durum;
              break;

            case 26:
              Hall_26 = son_rotor_durum;
              break;

            // geri
            case 46:
              Hall_64 = son_rotor_durum;
              break;

            case 62:
              Hall_26 = son_rotor_durum;
              break;

            case 23:
              Hall_32 = son_rotor_durum;
              break;

            case 31:
              Hall_13 = son_rotor_durum;
              break;

            case 15:
              Hall_51 = son_rotor_durum;
              break;

            case 54:
              Hall_45 = son_rotor_durum;
              break;
          }
          hall_gecmis_durum = hall_durum;
        }
      }

     pwm_kapalı();  // pwm sinyallerini kapatıyor

     //timerları ortaya çekiyor duty cycle
     TIM1->CCR1 = 1023;
     TIM1->CCR2 = 1023;
     TIM1->CCR3 = 1023;

     MS.motor_durumu = false;     //motor durumları sıfırlanıyor
     MS.i_d = 0;
     MS.i_q = 0;
     MS.u_d = 0;
     MS.u_q = 0;

     if (son_rotor_yonu == 1)  //motorun yönü eeproma kaydedil
     {

       hall_donus_yonu = 1;
     }
     else
     {
       hall_donus_yonu = -1;
     }
     MS.motor_durumu = false;  //Motor artık normal çalışmaya hazır demektir. Kalibrasyon tamamlandı.
     kalibrasyon_modu = false;
   }

   /*Bu aşkın adresi bir çıkmaz sokak*/

   void motor_slow_loop(MotorStatePublic_t* motorStatePublic) //motorun her 10 ms’de bir yapılan düşük frekanslı kontrolleri
   {
	   if(kalibrasyon_modu == true)
		   return;

	MotorStatePublic_t* MSP = motorStatePublic;
    MS.fren = MSP->fren;

    MS.i_q_setpoint =  MSP ->i_q_gaz_pedali;  //i_q_gaz_pedali  i_q_gaz_pedali_q31
    MS.i_d_setpoint = 0;

    // enable PWM if power is wanted and speed is lower than idle speed
   if (anlik_pedal_degeri >=2598  && pwm_durum() == 0)
   {
	   // PWM çıkışlarını aktif etmek için sabit bir değer
      TIM1->CCR1 = 1023;
      TIM1->CCR2 = 1023;
      TIM1->CCR3 = 1023;

      son_rotor_yonu =i8_vites;
      pwm_açık();

      hareketsiz_durum();
  }
    else
    {

       // see if PWM should be disable
       if (anlik_pedal_degeri <=1300)
       {
         if (pwm_durum())
         {
          pwm = false;
           pwm_kapalı();
           hareketsiz_durum();
         }} } }

   // PI Control
   q31_t PI_control(PI_control_t* PI_c)
   {
	 normalize_recent =(float) (PI_c->recent_value / Q31_SCALE)*20000;   //bunu düzgünce yapmadım motor slow loopda sıkıntım var
	 normalize_setpoint =(float) (PI_c->setpoint / Q31_SCALE)*20000;

	 q31_t q31_p; //proportional part
     q31_p = ((normalize_setpoint - normalize_recent)*PI_c->gain_p); //HATA*Kp
     PI_c->integral_part += ((normalize_setpoint - normalize_recent)*PI_c->gain_i);//HATA*Ki

     if (PI_c->integral_part > PI_c->limit_i ) PI_c->integral_part = PI_c->limit_i;
     if (PI_c->integral_part < -(PI_c->limit_i)) PI_c->integral_part = -(PI_c->limit_i);
     if (pwm_durum() == false) PI_c->integral_part = 0 ; // PWM sıfırsa integrali sıfırla

     //kontrol çıkışının çok hızlı değişmesini engeller max_step kadar artış sağlar
     if (q31_p+PI_c->integral_part > PI_c->out+PI_c->max_step) PI_c->out+=PI_c->max_step;
     else if  (q31_p+PI_c->integral_part < PI_c->out-PI_c->max_step) PI_c->out-=PI_c->max_step;
     else PI_c->out=(q31_p+PI_c->integral_part);

     if (PI_c->out>PI_c->limit_output)  PI_c->out = PI_c->limit_output;
     if (PI_c->out<-(PI_c->limit_output)) PI_c->out = -(PI_c->limit_output); // negatif voltajı engelle
     if (pwm_durum() == false) PI_c->out = 0 ; //PWM sıfırsa çıkışı sıfırla

     return ((PI_c->out/20000)*Q31_SCALE)>>4 ;   //çok büyük değerler verdim
   }

   void runPIcontrol()
   {
     PI_iq.recent_value = MS.i_q;
     PI_id.recent_value = MS.i_d;

     PI_iq.setpoint = MS.i_q_setpoint;
     PI_id.setpoint = 0;
   //  PI_id.setpoint = MS.i_d_setpoint;

     MS.u_q = PI_control(&PI_iq);
    // q31_u_d_temp =-PI_control(&PI_id);  //eksi olmalı mı?????

    /*if(MS.motor_durumu == true)
       MS.u_d = q31_u_d_temp;
    else  MS.u_d = 0; */
     MS.u_d = 0;
   }
   void motor_init(MotorConfig_t* motorConfig, MotorStatePublic_t* motorStatePublic)
   {
     p_MotorStatePublic = motorStatePublic; // copy to a local pointer
     p_MotorConfig = motorConfig; // copy to a local pointer

     MS.motor_durumu = false;
     MS.i_q_setpoint = 0;
     MS.i_d_setpoint = 0;

     PI_id.gain_i = I_FACTOR_I_D;  //Motor empedansı (L ve R), örnekleme süresi ve akım ölçeği hesaplanıcak *********
     PI_id.gain_p = P_FACTOR_I_D;
     PI_id.setpoint = 0;
     PI_id.limit_output = _U_MAX;
     PI_id.max_step = 2000; //5000 startup da çok agresif davranıyorsa düşür 200
     PI_id.shift = 10;
     PI_id.limit_i = 1800; //1800 hesaplanıcak

     PI_iq.gain_i = I_FACTOR_I_Q;
     PI_iq.gain_p = P_FACTOR_I_Q;
     PI_iq.setpoint = 0;
     PI_iq.limit_output = 40.0f; //U_MAX  SVPWM ÜST SINIRI 66.0f çok geldi
     PI_iq.max_step = 2.0f; //5000 200
     PI_iq.shift = 10;
     PI_iq.limit_i = 40.0f; //_U_MAX

     TIM1->CCR4 = TRIGGER_VARSAYILAN; //ADC sampling just before timer overflow (just before middle of PWM-Cycle)

     pwm_kapalı();      //ilk başlatıldığında motorun istem dışı dönmesini engelle
     TIM1->CCR1 = 1023; //Başlangıçta tüm duty cycle'lar nötr noktaya çekiliyor
     TIM1->CCR2 = 1023;
     TIM1->CCR3 = 1023;

     HAL_Delay(1000);

     // set variables to value from emulated EEPROM only if valid
     if (hall_donus_yonu != 0xFFFF)
     {

     }
     else{
     	motor_açık_çevrim_kalibrasyon();
     }
     HAL_Delay(5);
     pwm_kapalı();
     hareketsiz_durum();
   }
   void svpwm(q31_t q31_u_alpha, q31_t q31_u_beta)
   {
   //Burada kullanılan SVPWM algoritması, ST’nin UM1052 dökümanının 4.9 numaralı bölümünde anlatıldığı gibi uygulanmıştır.
     q31_t q31_U_alpha = (_SQRT3 * _T * q31_u_alpha) >> 4;
     q31_t q31_U_beta = -_T * q31_u_beta;
     q31_t X = q31_U_beta;
     q31_t Y = (q31_U_alpha + q31_U_beta) >> 1;
     q31_t Z = (q31_U_beta - q31_U_alpha) >> 1;
     //Sector 1 & 4
     if ((Y >= 0 && Z < 0 && X > 0) || (Y < 0 && Z >= 0 && X <= 0))
     {
       switchtime[0] = ((_T + X - Z) >> 12) + (_T >> 1); // right shift 11 for dividing by peroid (=2^11), right shift 1 for dividing by 2
       switchtime[1] = switchtime[0] + (Z >> 11);
       switchtime[2] = switchtime[1] - (X >> 11);
     }
     //Sector 2 & 5
     else if ((Y >= 0 && Z >= 0) || (Y < 0 && Z < 0))
     {
       switchtime[0] = ((_T + Y - Z) >> 12) + (_T >> 1);
       switchtime[1] = switchtime[0] + (Z >> 11);
       switchtime[2] = switchtime[0] - (Y >> 11);
     }
     //Sector 3 & 6
     else if ((Y < 0 && Z >= 0 && X > 0) || (Y >= 0 && Z < 0 && X <= 0))
     {
       switchtime[0] = ((_T + Y - X) >> 12) + (_T >> 1);
       switchtime[2] = switchtime[0] - (Y >> 11);
       switchtime[1] = switchtime[2] + (X >> 11);
     }
   }

   //get you out of my mind
   void FOC_calculation(q31_t int16_i_as, q31_t int16_i_bs, q31_t q31_teta, MotorState_t *MS)
   {
	   foc = true;
     q31_t q31_i_alpha = 0;
     q31_t q31_i_beta = 0;
     q31_t q31_u_alpha = 0;
     q31_t q31_u_beta = 0;
     q31_t q31_i_d = 0;
     q31_t q31_i_q = 0;
     q31_t sinevalue = 0, cosinevalue = 0;
       // Clark dönüşümü
     arm_clarke_q31((q31_t) int16_i_as, (q31_t) int16_i_bs, &q31_i_alpha, &q31_i_beta);

     q31_sin_cos(q31_teta, &sinevalue, &cosinevalue);
//arm_sin_cos_q31(q31_teta, &sinevalue, &cosinevalue);

     if (sinevalue == (q31_t)-2147483648) sinevalue = -2147483647;
     if (cosinevalue == (q31_t)2147483648) cosinevalue = 2147483647;

     // Park dönüşümü
     arm_park_q31(q31_i_alpha, q31_i_beta, &q31_i_d, &q31_i_q, sinevalue, cosinevalue);

     //akım filtreleme
     q31_i_q_fil -= q31_i_q_fil >> 4;
     q31_i_q_fil += q31_i_q;
     MS->i_q = q31_i_q_fil >> 4;

     q31_i_d_fil -= q31_i_d_fil >> 4;
     q31_i_d_fil += q31_i_d;
     MS->i_d = q31_i_d_fil >> 4;

       runPIcontrol();

     // inverse Park dönüşümü
     arm_inv_park_q31(MS->u_d, MS->u_q, &q31_u_alpha, &q31_u_beta, -sinevalue, cosinevalue);
     //spwm alogritmasını çağır
     svpwm(q31_u_alpha, q31_u_beta);
   }

   //LOW TİDE

   q31_t adcden_akıma(uint16_t adc_deger)
   {
       // ADC değeri -> Voltaj (V)
        adc_volt = ((float)adc_deger / ADC_RES) * VREF;

       // Ofsetten farkı bul → Akıma çevir (pozitif ya da negatif olabilir)
        akim = (adc_volt - ACS_SIFIRDA_VOLT) / ACS_DUYARLILIK;

        return akim*1000;   //(q31_t)((akim / FAZ_MAX_A) * Q31_SCALE); // Amper  MAX_AKIM
   }
   void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
      {
	   ham_faz_akimi_1 =  HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
	   ham_faz_akimi_2 =  HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2);

	   faz1_akimi = adcden_akıma(ham_faz_akimi_1);
	   faz2_akimi = adcden_akıma(ham_faz_akimi_2);

	   if(MS.motor_durumu == false)  //rotor açısıyla eşitliyor
      {
    	  son_rotor_durum = hall_rotor_durum +  deg_30;
      }
      // PWM açıksa FOC çalıştır
             if (pwm_durum())
             {
               nor_son_rotor_durum = (son_rotor_durum * 360) / Q31_SCALE ;
               rad_son_rotor_durum = nor_son_rotor_durum * 0.01745329252f; //açı -> rad
               FOC_calculation(faz1_akimi, faz2_akimi, rad_son_rotor_durum, &MS);   //son rotor durumunu da değiştir
             }
             if(switchtime[0] > 2046 || switchtime[1] > 2046 || switchtime[2] > 2046)
             {
            	 pwm_kapalı();
            	 TIM1->CCR1 = 1023;
            	 TIM1->CCR2 = 1023;
            	 TIM1->CCR3 = 1023;
             }
             else {
            	 //  FOC_calculation() da hesaplanan PWM değerleri bunların içine yazılıyor
            	 TIM1->CCR1 = (uint16_t) switchtime[0];
            	 TIM1->CCR2 = (uint16_t) switchtime[1];
            	 TIM1->CCR3 = (uint16_t) switchtime[2];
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
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_CAN1_Init();
  MX_ADC2_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIM_Base_Start_IT(&htim1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);  //ADC tetiklemesi için
  HAL_TIM_Base_Start_IT(&htim2);
  HAL_TIM_Base_Start_IT(&htim3);
  HAL_ADCEx_InjectedStart_IT(&hadc1);
  /* HAL_CAN_Start(&hcan1);
  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING); */

  init_motor();

  //gaz pedalına yüzde elliden fazla basarsan motoru çalıştırmaya hazır hale getirirsin
 // if (MSPublic.adcData[GAZPEDALI_ADC_DİZİ_SIRASI] > (GAZPEDALIBOSTA + ((GAZPEDALIMAX - GAZPEDALIBOSTA) >> 1)))
 	   //  {
 	      //  motor_açık_çevrim_kalibrasyon();
 	    // }
  /*if (MSPublic.adcData[THROTTLE_ADC_ARRAY_POSITION] > (THROTTLEOFFSET + ((THROTTLEMAX - THROTTLEOFFSET) * 2 / 10)))
   yüzde 20 basılması için  */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  foc = false;
	  debug_ccr4 = TIM1->CCR4;
	  HAL_ADC_Start(&hadc2);
	  HAL_ADC_PollForConversion(&hadc2, 500);
	  MSPublic.adcData[4]=HAL_ADC_GetValue(&hadc2);
	  anlik_pedal_degeri = MSPublic.adcData[4];
	   // Eğer pedal ilk kez %50 üstüne çıktıysa ve daha önce serbest bırakıldıysa
	   if (!pedal_tetiklendi && pedal_serbest_birakildi && anlik_pedal_degeri > pedal_esigi)
	   {
	       motor_açık_çevrim_kalibrasyon();
	       pedal_tetiklendi = true;
	       pedal_serbest_birakildi = false;
	   }

	   // Eğer pedal değeri neredeyse sıfıra düştüyse serbest bırakıldı olarak işaretle
	   else if (anlik_pedal_degeri < (GAZPEDALIBOSTA + 10))
	   {
	       pedal_tetiklendi = false;
	       pedal_serbest_birakildi = true; }


	      //her 20ms de if bloğunu çalıştır (systick_sayacı_eski != systick_sayacı) && // only at a change
	   // if ((systick_sayacı_eski != systick_sayacı) &&  (systick_sayacı % 20) == 0)
	  //  {
	   //  systick_sayacı_eski = systick_sayacı;

	      // low pass filter torque signal
	      static uint32_t ui32_throttle_acc = 0;
	      uint16_t ui32_throttle;
	      ui32_throttle_acc -= ui32_throttle_acc >> 2;
	      ui32_throttle_acc += MSPublic.adcData[GAZPEDALI_ADC_DİZİ_SIRASI];
	      ui32_throttle = ui32_throttle_acc >> 2;

	      // map throttle to motor current
	      // check to see if throttle value is at least half of the expected offset, if not, probably the throttle is not connected
	      if (ui32_throttle > (GAZPEDALIBOSTA >> 1)) {
	       // MSPublic.i_q_gaz_pedali = (q31_t)((int32_t)( ui32_throttle- GAZPEDALIBOSTA)* Q31_SCALE) / (GAZPEDALIMAX - GAZPEDALIBOSTA);
	    	 MSPublic.i_q_gaz_pedali = map(ui32_throttle, 2598, GAZPEDALIMAX,0,20000); //GAZPEDALIBOSTA
	    	// MSPublic.i_q_gaz_pedali_q31 =(q31_t)( (MSPublic.i_q_gaz_pedali / 20000) * Q31_SCALE) ;
	      } else {
	        MSPublic.i_q_gaz_pedali = 0;
	      }

	   // }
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 84;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV4;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};
  ADC_InjectionConfTypeDef sConfigInjected = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 2;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = 2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configures for the selected ADC injected channel its corresponding rank in the sequencer and its sample time
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_0;
  sConfigInjected.InjectedRank = 1;
  sConfigInjected.InjectedNbrOfConversion = 2;
  sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_3CYCLES;
  sConfigInjected.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONVEDGE_RISINGFALLING;
  sConfigInjected.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJECCONV_T1_CC4;
  sConfigInjected.AutoInjectedConv = DISABLE;
  sConfigInjected.InjectedDiscontinuousConvMode = DISABLE;
  sConfigInjected.InjectedOffset = 0;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configures for the selected ADC injected channel its corresponding rank in the sequencer and its sample time
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_1;
  sConfigInjected.InjectedRank = 2;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief ADC2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC2_Init(void)
{

  /* USER CODE BEGIN ADC2_Init 0 */

  /* USER CODE END ADC2_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC2_Init 1 */

  /* USER CODE END ADC2_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
  hadc2.Init.ScanConvMode = ENABLE;
  hadc2.Init.ContinuousConvMode = ENABLE;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc2.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.NbrOfConversion = 1;
  hadc2.Init.DMAContinuousRequests = DISABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_15CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */

  /* USER CODE END ADC2_Init 2 */

}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 16;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_1TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_1TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 1;
  htim1.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
  htim1.Init.Period = 2046;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_OC4REF;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  __HAL_TIM_DISABLE_OCxPRELOAD(&htim1, TIM_CHANNEL_3);
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 13;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 127;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 64000;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 83;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 7999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim3, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */
  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pins : SD1_Pin SD2_Pin SD3_Pin */
  GPIO_InitStruct.Pin = SD1_Pin|SD2_Pin|SD3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : HALL_3_Pin HALL_2_Pin HALL_1_Pin */
  GPIO_InitStruct.Pin = HALL_3_Pin|HALL_2_Pin|HALL_1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI4_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI4_IRQn);

  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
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
	  motor_pwm_kapalı();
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
