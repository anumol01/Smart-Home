/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "lcd.h"
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include "m95640_driver.h"
#include <string.h>
#include "semphr.h"
#include <stdint.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
    MODE_FAN = 0,
    MODE_LIGHT
} DeviceMode;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* IR codes */
#define IR_POWER        0x01FE48B7u
#define IR_MODE         0x01FE58A7u
#define IR_PLAY_PAUSE   0x01FE807Fu
#define IR_1            0x01FE50AFu
#define IR_2            0x01FED827u
#define IR_3            0x01FEF807u

/* Fan PWM on PA9 = TIM1_CH2 */
#define FAN_PWM_TIMER       htim1
#define FAN_PWM_CHANNEL     TIM_CHANNEL_2
/* --- IR Light on separate LED via TIM4 PWM --- */
#define IR_LED_PWM_TIMER    htim4
#define IR_LED_PWM_CHANNEL  TIM_CHANNEL_3   /* PB8 */

/* H-Bridge for fan direction/enable */
#define FAN_IN1_Port        GPIOA
#define FAN_IN1_Pin         GPIO_PIN_11
#define FAN_IN2_Port        GPIOA
#define FAN_IN2_Pin         GPIO_PIN_12

/* Light relay (active LOW) */
#define LIGHT_Port          GPIOC
#define LIGHT_Pin           GPIO_PIN_2
QueueHandle_t btQueue;
static uint8_t btRxByte;
#define EEPROM_ADDRESS 0X0000  //
#define LED_GREEN_ON()   (GPIOC->ODR |=  (1U<<8))
#define LED_GREEN_OFF()  (GPIOC->ODR &= ~(1U<<8))
#define LED_RED_ON()     (GPIOC->ODR |=  (1U<<12))
#define LED_RED_OFF()    (GPIOC->ODR &= ~(1U<<12))
#define USERS_MAX              5
#define USER_SLOT_SIZE         8      // bytes reserved per user
#define USER_CODE_LEN          4
#define USER_SLOT_ADDR(uidx)   (0x0000 + ((uidx) * USER_SLOT_SIZE))

/* Buttons (ensure these aliases exist from CubeMX) */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static volatile uint8_t rxData;        // UART2 byte (Bluetooth)

/* IR state */
static bool       systemOn    = false;     // gates only IR path
static DeviceMode currentMode = MODE_FAN;  // default when IR power ON

/* Device states */
static bool       fanOn       = false;
static bool       lightOn     = false;
static int        fanPct      = 50;        // 30/50/80 via IR
static int        lightPct    = 50;        // for LCD display only (no PWM yet)
static bool irLedOn   = false;  // remote-controlled LED ON/OFF
static int  irLedPct  = 50;     // 30/50/80 via remote

/* Debounce */
static uint8_t prevLightBtn = 1;
static uint8_t prevFanBtn   = 1;
// === Keypad Configuration ===
const char keymap[4][4] = {
    {'1', '2', '3', 'A'},
    {'4', '5', '6', 'B'},
    {'7', '8', '9', 'C'},
    {'*', '0', '#', 'D'}
};
char key = 0;
uint32_t taskprofiler = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void Fan_SetDutyPercent(int pct);
static void SetFan_HW(bool on);    // hardware only (no LCD)
static void SetLight_HW(bool on);  // hardware only (no LCD)

static void ShowTopLine(void);
static void ShowBottomLine_Info(void);

static void Process_BT_Command(uint8_t c); // USART2

static void vControlTask(void *argument);
void GPIO_Init(void);
void Task_Keypad(void *params);
char Keypad_Scan(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void ShowTopLine(void)
{
    if (!systemOn) {
        lprint(0x80, "Press POWER    ");
        return;
    }
    if (currentMode == MODE_FAN) lprint(0x80, "Fan Mode       ");
    else                         lprint(0x80, "Light Mode     ");
}

/* Do NOT show ON/OFF words.
   Fan: show last % if any; if fan is OFF keep showing the last % (no 'OFF').
   Light: show brightness % (lightPct) irrespective of ON/OFF. */
static void ShowBottomLine_Info(void)
{
    char line[20];
    if (!systemOn) {
        lprint(0xC0, "                ");
        return;
    }

    if (currentMode == MODE_FAN) {
        snprintf(line, sizeof(line), "Fan %d%%       ", fanPct);
    } else {
        snprintf(line, sizeof(line), "Light %d%%     ", irLedPct);  // <-- use IR LED %
    }

    lprint(0xC0, line);
}

/* ===== Fan PWM ===== */
static void Fan_SetDutyPercent(int pct)
{
    if (pct < 0)   pct = 0;
    if (pct > 100) pct = 100;
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&FAN_PWM_TIMER);
    uint32_t ccr = (uint32_t)(((arr + 1) * pct) / 100);
    __HAL_TIM_SET_COMPARE(&FAN_PWM_TIMER, FAN_PWM_CHANNEL, ccr);
}

/* ===== Hardware control only (no LCD here) ===== */
static void SetFan_HW(bool on)
{
    fanOn = on;
    if (fanOn) {
        HAL_GPIO_WritePin(FAN_IN1_Port, FAN_IN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(FAN_IN2_Port, FAN_IN2_Pin, GPIO_PIN_RESET);
        Fan_SetDutyPercent(fanPct);   // apply current speed
    } else {
        HAL_GPIO_WritePin(FAN_IN1_Port, FAN_IN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(FAN_IN2_Port, FAN_IN2_Pin, GPIO_PIN_RESET);
        Fan_SetDutyPercent(0);
    }
}

static void SetLight_HW(bool on)
{
    lightOn = on;
    if (lightOn) HAL_GPIO_WritePin(LIGHT_Port, LIGHT_Pin, GPIO_PIN_RESET); // active LOW = ON
    else         HAL_GPIO_WritePin(LIGHT_Port, LIGHT_Pin, GPIO_PIN_SET);   // OFF
}
static void IRLed_SetDutyPercent(int pct)
{
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&IR_LED_PWM_TIMER);
    uint32_t ccr = (uint32_t)(((arr + 1) * pct) / 100);
    __HAL_TIM_SET_COMPARE(&IR_LED_PWM_TIMER, IR_LED_PWM_CHANNEL, ccr);
}

static void SetIRLed_HW(bool on)
{
    irLedOn = on;
    if (irLedOn) IRLed_SetDutyPercent(irLedPct);
    else         IRLed_SetDutyPercent(0);
}
void GPIO_Init(void)
{
    RCC->AHB1ENR |= (1 << 0) | (1 << 1) | (1 << 2); // Enable GPIOA, GPIOB, GPIOC
    // PB2–PB5: Rows as output
    for (int i = 0; i < 4; i++)
    {
        GPIOB->MODER &= ~(3 << (i * 2));
        GPIOB->MODER |= (1 << (i * 2));
        GPIOB->ODR |= (1 << i); // Set high
    }
    // PB6–PB7: Columns as input pull-up
    for (int i = 4; i < 8; i++)
    {
        GPIOB->MODER &= ~(3 << (i * 2));
        GPIOB->PUPDR &= ~(3 << (i * 2));
        GPIOB->PUPDR |= (1 << (i * 2));
    }
    GPIOC->MODER &= ~(3 << (8 * 2));
    GPIOC->MODER |= (1 << (8 * 2));
    GPIOC->MODER &= ~(3 << (12 * 2));
    GPIOC->MODER |= (1 << (12 * 2));
}
char Keypad_Scan(void)
{
    const uint8_t row_pins[4] = {0, 1, 2, 3};   // PB0–PB3 (rows)
    const uint8_t col_pins[4] = {4, 5, 6, 7};   // PB4–PB7 (cols)

    for (int row = 0; row < 4; row++)
    {
        // Set all rows high first
        for (int r = 0; r < 4; r++) GPIOB->ODR |=  (1U << row_pins[r]);
        // Pull current row low
        GPIOB->ODR &= ~(1U << row_pins[row]);

        vTaskDelay(pdMS_TO_TICKS(2)); // debounce settle

        for (int col = 0; col < 4; col++)
        {
            if ((GPIOB->IDR & (1U << col_pins[col])) == 0)
            {
                vTaskDelay(pdMS_TO_TICKS(20)); // debounce
                if ((GPIOB->IDR & (1U << col_pins[col])) == 0)
                {
                    while ((GPIOB->IDR & (1U << col_pins[col])) == 0) { /* wait release */ }
                    return keymap[row][col];
                }
            }
        }
    }
    return 0;
}
static void EEPROM_ReadUserCode(uint8_t userIdx /*0..4*/, char out[USER_CODE_LEN+1])
 {
     uint32_t addr = USER_SLOT_ADDR(userIdx);
     uint8_t buf[USER_CODE_LEN];
     EepromReadBuffer_HAL(addr, buf, USER_CODE_LEN);
     for (int i=0;i<USER_CODE_LEN;i++) out[i] = (char)buf[i];
     out[USER_CODE_LEN] = '\0';
 }

 static void EEPROM_WriteUserCode(uint8_t userIdx /*0..4*/, const char code[USER_CODE_LEN])
 {
     uint32_t addr = USER_SLOT_ADDR(userIdx);
     EepromWriteBuffer_HAL(addr, (uint8_t*)code, USER_CODE_LEN);
 }

 /* If slot is blank (all 0xFF), default it to "1234" once */
 static void EEPROM_EnsureDefaults(void)
 {
     for (uint8_t u=0; u<USERS_MAX; u++)
     {
         uint8_t raw[USER_CODE_LEN];
         EepromReadBuffer_HAL(USER_SLOT_ADDR(u), raw, USER_CODE_LEN);
         bool blank = true;
         for (int i=0;i<USER_CODE_LEN;i++) if (raw[i] != 0xFF) { blank = false; break; }
         if (blank) {
             const char def[USER_CODE_LEN] = {'1','2','3','4'};
             EepromWriteBuffer_HAL(USER_SLOT_ADDR(u), (uint8_t*)def, USER_CODE_LEN);
             vTaskDelay(pdMS_TO_TICKS(5)); // small settle
         }
     }
 }

 /* ======= LCD helpers (your lcd.c uses lprint(addr, str)) ======= */
 static void LCD_Clear2(void)
 {
     lprint(0x80, "                "); // 16 spaces
     lprint(0xC0, "                ");
 }

 static void LCD_ShowTop(const char* s)
 {
     char line[17] = "                ";
     strncpy(line, s, 16);
     lprint(0x80, line);
 }

 static void LCD_ShowBottom(const char* s)
 {
     char line[17] = "                ";
     strncpy(line, s, 16);
     lprint(0xC0, line);
 }

 /* ======= Input helpers (use your Keypad_Scan) ======= */
 static char wait_key_blocking(void)
 {
     char k;
     do { k = Keypad_Scan(); vTaskDelay(pdMS_TO_TICKS(20)); } while (k == 0);
     return k;
 }

 /* Read a single User ID (1..5) then require '#' to confirm.
    Returns 0..4 on success, 0xFF on cancel/error. */
 static uint8_t read_user_id(void)
 {
     LCD_Clear2();
     LCD_ShowTop("EnterUserID 1-5:");
     LCD_ShowBottom("Then press #");

     char id_char = 0;
     while (1)
     {
         char k = wait_key_blocking();
         if (k >= '1' && k <= '5') {
             id_char = k;
             char msg[17] = "Selected: X     ";
             msg[10] = id_char;
             LCD_ShowBottom(msg);
         } else if (k == '#') {
             if (id_char >= '1' && id_char <= '5') {
                 return (uint8_t)(id_char - '1'); // 0..4
             }
             // ignore # if no valid id yet
         } else if (k == '*') {
             // allow restart
             return 0xFF;
         }
     }
 }

 /* Read 4 digits then require '#'. Stores digits in out[0..3]. */
 static bool read_code_4(char out[USER_CODE_LEN])
 {
     LCD_Clear2();
     LCD_ShowTop("Security Code:");
     char shown[17] = "Code:            ";
     uint8_t idx = 0;

     while (1)
     {
         char k = wait_key_blocking();
         if (k >= '0' && k <= '9') {
             if (idx < USER_CODE_LEN) {
                 out[idx++] = k;
                 // show progress (****)
                 int pos = 6 + idx - 1; // after "Code: "
                 if (pos >= 0 && pos < 16) shown[pos] = '*';
                 LCD_ShowBottom(shown);
             }
         } else if (k == '#') {
             if (idx == USER_CODE_LEN) return true;
             // ignore # until 4 digits entered
         } else if (k == '*') {
             return false; // cancel
         }
     }
 }

/* ===== Bluetooth (USART2) =====
   As in your original code:
   '1' -> Light ON
   '2' -> Light OFF
   '3' -> Fan ON
   '4' -> Fan OFF
   No LCD changes. Independent of systemOn. */
static void Process_BT_Command(uint8_t c)
{
    switch (c) {
        case '1': SetLight_HW(true);  break;
        case '2': SetLight_HW(false); break;
        case '3': SetFan_HW(true);    break;
        case '4': SetFan_HW(false);   break;
        default: break;
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        Process_BT_Command(rxData);
        HAL_UART_Receive_IT(&huart2, &rxData, 1);
    }
}

/* ===== Main control task (single task) ===== */
void Task_Keypad(void *params)
 {
     /* One-time defaults and UI */
     EEPROM_EnsureDefaults();

     LCD_Clear2();
     LCD_ShowTop("Welcome");

     LED_GREEN_OFF();
     LED_RED_OFF();

     /* Step 2: Wait for '*' to begin authentication */
     LCD_ShowBottom("Press * to start");
     while (1) {
         if (Keypad_Scan() == '*') break;
         vTaskDelay(pdMS_TO_TICKS(50));
     }

     while (1)
     {
         LED_GREEN_OFF();
         LED_RED_OFF();

         /* --- User ID step --- */
         uint8_t userIdx;
         while (1) {
             userIdx = read_user_id();
             if (userIdx < USERS_MAX) break;           // got valid 0..4
             // if 0xFF (cancel), re-prompt
         }

         /* --- Security Code step --- */
         char entered[USER_CODE_LEN];
         if (!read_code_4(entered)) {
             // canceled -> back to user id
             continue;
         }

         /* --- Verify against EEPROM for that user --- */
         char stored[USER_CODE_LEN+1];
         EEPROM_ReadUserCode(userIdx, stored);

         if (strncmp(entered, stored, USER_CODE_LEN) == 0) {
             /* ===== MATCH ===== */
             LCD_Clear2();
             LCD_ShowTop("Access Granted");
             LED_GREEN_ON();
             vTaskDelay(pdMS_TO_TICKS(800));
             LED_GREEN_OFF();

             /* ---- Menu ---- */
             while (1) {
                 LCD_Clear2();
                 LCD_ShowTop("Menu:");
                 LCD_ShowBottom("A=Chg Pwd : B=Enter");
                 char k = wait_key_blocking();

                 if (k == 'A') {
                     /* Change password */
                     LCD_Clear2();
                     LCD_ShowTop("New Security Code:");
                     char newcode[USER_CODE_LEN];
                     if (read_code_4(newcode)) {
                         EEPROM_WriteUserCode(userIdx, newcode);
                         vTaskDelay(pdMS_TO_TICKS(10));
                         LCD_Clear2();
                         LCD_ShowTop("Password Changed!");
                         vTaskDelay(pdMS_TO_TICKS(1200));
                     }
                     // Back to user ID step
                     break;
                 }
                 else if (k == 'B') {
                     /* Enter the system (placeholder) */
                     LCD_Clear2();
                     LCD_ShowTop("Entering System...");
                     vTaskDelay(pdMS_TO_TICKS(1200));
                     xTaskCreate(vControlTask, "CTRL", 512, NULL, tskIDLE_PRIORITY + 1, NULL);
                     // TODO: jump to your app / give semaphore, etc.
                     // Back to user ID step per your doc.
                     vTaskDelete(NULL);
                 }
                 // otherwise ignore and keep showing menu
             }
         }
         else {
             /* ===== NO MATCH ===== */
             LCD_Clear2();
             LCD_ShowTop("Access Denied.");
             LCD_ShowBottom("Try Again!");
             LED_RED_ON();
             vTaskDelay(pdMS_TO_TICKS(1200));
             LED_RED_OFF();
             // return to User ID step
         }
     }
 }

static void vControlTask(void *argument)
{
    uint32_t code;

    LcdInit();
    lprint(0x80, "Press POWER    ");
    lprint(0xC0, "                ");

    /* Start PWM output for fan (TIM1 CH2 @ PA9) */
    HAL_TIM_PWM_Start(&FAN_PWM_TIMER, FAN_PWM_CHANNEL);
    Fan_SetDutyPercent(0);  // initially 0
    /* Start PWM for IR LED (TIM4 CH3 @ PB8) */
    HAL_TIM_PWM_Start(&IR_LED_PWM_TIMER, IR_LED_PWM_CHANNEL);
    IRLed_SetDutyPercent(0);   // start OFF

    /* Prime UART RX (Bluetooth) */
    HAL_UART_Receive_IT(&huart2, &rxData, 1);

    for (;;)
    {
        /* ----- Manual Buttons (independent of IR power) ----- */
        uint8_t lightBtn = HAL_GPIO_ReadPin(SW_LIGHT_GPIO_Port, SW_LIGHT_Pin);
        if (prevLightBtn == 1 && lightBtn == 0) { // falling edge
            SetLight_HW(!lightOn);               // no LCD change
        }
        prevLightBtn = lightBtn;

        uint8_t fanBtn = HAL_GPIO_ReadPin(SW_FAN_GPIO_Port, SW_FAN_Pin);
        if (prevFanBtn == 1 && fanBtn == 0) {    // falling edge
            SetFan_HW(!fanOn);                   // no LCD change
        }
        prevFanBtn = fanBtn;

        /* ----- IR Remote handling (gated by systemOn where needed) ----- */
        if (HX1838_GetCode(&code, 50) == pdPASS)
        {
            switch (code)
            {
                case IR_POWER:
                    systemOn = !systemOn;
                    if (systemOn) {
                        currentMode = MODE_FAN;
//                        fanPct   = 50;
//                        lightPct = 50;
//                        SetFan_HW(true);
//                        SetLight_HW(true);
                        lprint(0x80, "System ON      ");
                        lprint(0xC0, "Press MODE     ");
                    } else {
//                        SetFan_HW(false);
//                        SetLight_HW(false);
                        lprint(0x80, "System OFF     ");
                        lprint(0xC0, "Press POWER    ");
                    }
                    break;

                case IR_MODE:
                    if (systemOn) {
                        currentMode = (currentMode == MODE_FAN) ? MODE_LIGHT : MODE_FAN;
                        ShowTopLine();
                        ShowBottomLine_Info();
                    }
                    break;

                case IR_PLAY_PAUSE:
                    if (systemOn) {
                        if (currentMode == MODE_FAN) {
                            SetFan_HW(!fanOn);
                            ShowTopLine(); ShowBottomLine_Info();
                        } else {
                            SetIRLed_HW(!irLedOn);       // << remote light toggles PWM LED
                            ShowTopLine(); ShowBottomLine_Info();
                        }
                    }
                    continue;

                case IR_1:
                    if (systemOn) {
                        if (currentMode == MODE_FAN) {
                            fanPct = 30; if (fanOn) Fan_SetDutyPercent(fanPct);
                        } else {
                            irLedPct = 10; if (irLedOn) IRLed_SetDutyPercent(irLedPct);  // << apply if ON
                        }
                        ShowTopLine(); ShowBottomLine_Info();
                    }
                    continue;

                case IR_2:
                    if (systemOn) {
                        if (currentMode == MODE_FAN) {
                            fanPct = 50; if (fanOn) Fan_SetDutyPercent(fanPct);
                        } else {
                            irLedPct = 50; if (irLedOn) IRLed_SetDutyPercent(irLedPct);
                        }
                        ShowTopLine(); ShowBottomLine_Info();
                    }
                    continue;

                case IR_3:
                    if (systemOn) {
                        if (currentMode == MODE_FAN) {
                            fanPct = 80; if (fanOn) Fan_SetDutyPercent(fanPct);
                        } else {
                            irLedPct = 100; if (irLedOn) IRLed_SetDutyPercent(irLedPct);
                        }
                        ShowTopLine(); ShowBottomLine_Info();
                    }
                    continue;


                default:
                    break;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(50)); // debounce/pacing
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
  MX_USART2_UART_Init();
  MX_TIM2_Init();
  MX_TIM1_Init();
  MX_TIM4_Init();
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */
  HX1838_Init(&htim2, GPIO_PIN_5);

    // Ensure light relay starts OFF (active low -> set pin HIGH)
    HAL_GPIO_WritePin(LIGHT_Port, LIGHT_Pin, GPIO_PIN_SET);

    // Ensure fan outputs idle low
    HAL_GPIO_WritePin(FAN_IN1_Port, FAN_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(FAN_IN2_Port, FAN_IN2_Pin, GPIO_PIN_RESET);
    GPIO_Init();
      LcdInit();
      SpiEepromInit_HAL();
      xTaskCreate(Task_Keypad, "Keypad", 256, NULL, 2, NULL);

//    xTaskCreate(vControlTask, "CTRL", 512, NULL, tskIDLE_PRIORITY + 1, NULL);
    vTaskStartScheduler();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 192;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM3 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM3) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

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
