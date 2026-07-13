/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Главный файл прошивки STM32G431KBT6.
  *                   Здесь:
  *                   - настраиваются тактовые частоты,
  *                   - инициализируется USART2 (скорость 115200),
  *                   - в бесконечном цикле обрабатываются принятые команды,
  *                   - управляется светодиодом (мигание, включение/выключение),
  *                   - добавлено управление шаговым мотором через драйвер TMC2209.
  *
  * Протокол команд:
  *   LED_ON\n          → включить светодиод
  *   LED_OFF\n         → выключить светодиод
  *   LED_BLINK\n       → быстрое мигание (период 200 мс)
  *   MOTOR FWD <steps> <delay_us>\n   → вращать вперёд на steps шагов с задержкой delay_us мкс
  *                                       steps = 0  → крутить НЕПРЕРЫВНО, пока не придёт MOTOR STOP
  *   MOTOR REV <steps> <delay_us>\n   → вращать назад (steps = 0 → тоже непрерывно)
  *   MOTOR STOP\n      → остановить мотор
  *
  * Ответ: "OK\n" при успехе, "ERROR\n" при неизвестной команде.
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
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>      // Для strcmp() и strlen()
#include <stdlib.h>      // Для atoi() — преобразование строки в число
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* (пусто) */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// Пины для управления шаговым мотором
#define STEP_PIN   GPIO_PIN_0
#define STEP_PORT  GPIOA
#define DIR_PIN    GPIO_PIN_1
#define DIR_PORT   GPIOA

// Пин Enable (EN) драйвера TMC2209.
// ВАЖНО: подставьте РЕАЛЬНЫЙ пин, к которому физически подключен EN.
// Если EN не подключен или намертво привязан к GND, можно закомментировать
// все обращения к этому пину.
#define EN_PIN     GPIO_PIN_2   // Проверьте реальный пин!
#define EN_PORT    GPIOA        // Проверьте реальный порт!
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* (пусто) */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

// =====================================================================
// ПЕРЕМЕННЫЕ ДЛЯ УПРАВЛЕНИЯ МОТОРОМ
// =====================================================================

// Количество шагов, которое осталось выполнить (0 — движение завершено)
volatile uint32_t motor_steps_remaining = 0;

// Направление: 1 — вперёд, 0 — назад
volatile uint8_t motor_direction = 1;

// Задержка между шагами в микросекундах (чем меньше, тем выше скорость)
volatile uint32_t motor_delay_us = 200;

// Флаг: идёт ли сейчас движение (1 — мотор вращается, 0 — остановлен)
volatile uint8_t motor_busy = 0;

// Флаг непрерывного вращения: 1 — крутить без остановки, пока не придёт
// MOTOR STOP (используется, когда команда пришла с steps = 0);
// 0 — обычный режим на заданное количество шагов (motor_steps_remaining).
volatile uint8_t motor_continuous = 0;

// =====================================================================
// ПЕРЕМЕННЫЕ ДЛЯ ПРИЁМА КОМАНД ПО USART2 (ОСТАЛИСЬ БЕЗ ИЗМЕНЕНИЙ)
// =====================================================================

// Буфер для приёма команды. Максимальная длина – 63 байта + завершающий ноль.
volatile uint8_t rx_buffer[64];

// Индекс текущей позиции в буфере (сколько байт уже принято).
volatile uint16_t rx_index = 0;

// Флаг: 1 – команда полностью принята (достигнут символ '\n'), ждёт обработки.
volatile uint8_t cmd_received = 0;

// Флаг: разрешено ли мигание светодиода.
volatile uint8_t led_blink_enabled = 0;

// Время последнего переключения светодиода (в миллисекундах, от HAL_GetTick()).
uint32_t last_toggle = 0;

// Переменная для приёма одного байта по прерыванию (используется HAL).
uint8_t rx_byte;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
// Прототипы пользовательских функций
void UART1_SendByte(uint8_t byte);
void TMC2209_SetCurrent(uint8_t irun, uint8_t ihold);
void TMC2209_Init(void);
void step_pulse(void);
void motor_step(void);
void motor_enable(uint8_t enable); // управление EN пином
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// -----------------------------------------------------------------
// Функция отправки байта по UART1 (блокирующая) — для TMC2209
// -----------------------------------------------------------------
void UART1_SendByte(uint8_t byte)
{
    HAL_UART_Transmit(&huart1, &byte, 1, 100);
}

// -----------------------------------------------------------------
// Функция отправки команды TMC2209 (установка тока и режима)
// -----------------------------------------------------------------
void TMC2209_SetCurrent(uint8_t irun, uint8_t ihold)
{
    // irun  = 0..31 → ток движения (RMS)
    // ihold = 0..31 → ток удержания (RMS)
    // Для вашего мотора 1.68А рекомендуем:
    //   irun  ≈ 20 (≈ 1.3А RMS)
    //   ihold ≈ 5  (≈ 0.3А RMS) — значительно меньше, чтобы не грелся в покое

    // Команда записи в регистр IHOLD_IRUN (адрес 0x10)
    uint8_t sync = 0x05;        // синхробайт для UART
    uint8_t address = 0x00;     // адрес драйвера (по умолчанию 0x00)
    uint8_t reg = 0x10;         // регистр IHOLD_IRUN
    // Формат данных: биты [7:5] = IHOLD, биты [4:0] = IRUN
    uint8_t data = (ihold << 5) | (irun & 0x1F); // IHOLD в старших битах, IRUN в младших

    uint8_t command[5] = {sync, address, reg, data, 0x00};
    for (int i = 0; i < 5; i++)
        UART1_SendByte(command[i]);

    HAL_Delay(10);

    // Дополнительно настраиваем регистр GCONF (адрес 0x00) для включения stealthChop
    // и отключения режима spreadCycle.
    // Бит 2 (en_spreadCycle) = 0 → stealthChop включен.
    // Остальные биты оставляем по умолчанию (0).
    uint8_t gconf_data = 0x00;   // все биты = 0 → stealthChop активен
    reg = 0x00;                  // регистр GCONF
    command[0] = sync;
    command[1] = address;
    command[2] = reg;
    command[3] = gconf_data;
    command[4] = 0x00;
    for (int i = 0; i < 5; i++)
        UART1_SendByte(command[i]);

    HAL_Delay(10);
}

// -----------------------------------------------------------------
// Инициализация TMC2209
// -----------------------------------------------------------------
void TMC2209_Init(void)
{
    // Устанавливаем ток движения = 20 (~1.3А RMS), ток удержания = 5 (~0.3А RMS)
    TMC2209_SetCurrent(20, 5);
}

// -----------------------------------------------------------------
// Управление пином EN (Enable) драйвера.
// enable = 1 → включить драйвер (EN = LOW)
// enable = 0 → выключить драйвер (EN = HIGH)
// -----------------------------------------------------------------
void motor_enable(uint8_t enable)
{
#ifdef EN_PIN
    if (enable)
        HAL_GPIO_WritePin(EN_PORT, EN_PIN, GPIO_PIN_RESET); // LOW = включен
    else
        HAL_GPIO_WritePin(EN_PORT, EN_PIN, GPIO_PIN_SET);   // HIGH = выключен
#endif
}

// -----------------------------------------------------------------
// Функция генерации одного STEP-импульса
// -----------------------------------------------------------------
void step_pulse(void)
{
    HAL_GPIO_WritePin(STEP_PORT, STEP_PIN, GPIO_PIN_SET);
    // Минимальная задержка для TMC2209 (~1 мкс)
    for (volatile int i = 0; i < 20; i++); // ~1 мкс при 170 МГц
    HAL_GPIO_WritePin(STEP_PORT, STEP_PIN, GPIO_PIN_RESET);
}

// -----------------------------------------------------------------
// Функция выполнения одного шага мотора (если есть шаги)
// Вызывается из основного цикла, неблокирующая.
// -----------------------------------------------------------------
void motor_step(void)
{
    if (!motor_busy)
        return;

    // В непрерывном режиме шагов "не убывает" — просто крутим,
    // пока motor_busy не станет 0 (по команде MOTOR STOP).
    if (!motor_continuous && motor_steps_remaining == 0)
        return;

    // Устанавливаем направление
    HAL_GPIO_WritePin(DIR_PORT, DIR_PIN, motor_direction ? GPIO_PIN_SET : GPIO_PIN_RESET);

    // Генерируем один импульс STEP
    step_pulse();

    if (motor_continuous)
    {
        // Непрерывный режим: счётчик шагов не расходуем, ждём STOP.
        return;
    }

    // Уменьшаем счётчик оставшихся шагов
    motor_steps_remaining--;

    // Если шаги закончились — сбрасываем флаг занятости и выключаем драйвер
    if (motor_steps_remaining == 0)
    {
        motor_busy = 0;
        motor_enable(0); // выключаем драйвер, чтобы не грелся в покое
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
  /* (пусто) */
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  /* (пусто) */
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* (пусто) */
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

  // ВАЖНО: явно включаем драйвер TMC2209 через пин EN (Enable),
  // переводя его в LOW (обычно у TMC2209 EN активен низким
  // уровнем — LOW = драйвер включен, HIGH = выключен/спит).
  motor_enable(1); // включить драйвер

  // Инициализация TMC2209 через UART (установка токов и режима stealthChop)
  TMC2209_Init();

  // Включаем приём первого байта по прерыванию для USART2 (связь с ПК)
  HAL_UART_Receive_IT(&huart2, &rx_byte, 1);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // =============================================================
    // ОБРАБОТКА ПРИНЯТЫХ КОМАНД (из USART2)
    // =============================================================
    if (cmd_received)
    {
      cmd_received = 0; // Сбрасываем флаг

      // Сравниваем принятую строку с известными командами
      if (strcmp((char*)rx_buffer, "LED_ON") == 0)
      {
          led_blink_enabled = 0;
          HAL_GPIO_WritePin(LD2_PIN_GPIO_Port, LD2_PIN_Pin, GPIO_PIN_SET);
          char ok[] = "OK\n";
          HAL_UART_Transmit(&huart2, (uint8_t*)ok, strlen(ok), 100);
      }
      else if (strcmp((char*)rx_buffer, "LED_OFF") == 0)
      {
          led_blink_enabled = 0;
          HAL_GPIO_WritePin(LD2_PIN_GPIO_Port, LD2_PIN_Pin, GPIO_PIN_RESET);
          char ok[] = "OK\n";
          HAL_UART_Transmit(&huart2, (uint8_t*)ok, strlen(ok), 100);
      }
      else if (strcmp((char*)rx_buffer, "LED_BLINK") == 0)
      {
          led_blink_enabled = 1;
          HAL_GPIO_WritePin(LD2_PIN_GPIO_Port, LD2_PIN_Pin, GPIO_PIN_SET);
          char ok[] = "OK\n";
          HAL_UART_Transmit(&huart2, (uint8_t*)ok, strlen(ok), 100);
      }
      else if (strncmp((char*)rx_buffer, "MOTOR FWD", 9) == 0)
      {
          char* p = (char*)rx_buffer + 10; // пропускаем "MOTOR FWD "
          uint32_t steps = atoi(p);
          while (*p && *p != ' ') p++;
          if (*p == ' ') p++;
          uint32_t delay_us = atoi(p);

          // Перед началом движения включаем драйвер
          motor_enable(1);

          motor_direction = 1;
          motor_delay_us = delay_us;
          motor_steps_remaining = steps;
          motor_continuous = (steps == 0) ? 1 : 0;
          motor_busy = 1;

          char ok[] = "OK\n";
          HAL_UART_Transmit(&huart2, (uint8_t*)ok, strlen(ok), 100);
      }
      else if (strncmp((char*)rx_buffer, "MOTOR REV", 9) == 0)
      {
          char* p = (char*)rx_buffer + 10;
          uint32_t steps = atoi(p);
          while (*p && *p != ' ') p++;
          if (*p == ' ') p++;
          uint32_t delay_us = atoi(p);

          motor_enable(1);

          motor_direction = 0;
          motor_delay_us = delay_us;
          motor_steps_remaining = steps;
          motor_continuous = (steps == 0) ? 1 : 0;
          motor_busy = 1;

          char ok[] = "OK\n";
          HAL_UART_Transmit(&huart2, (uint8_t*)ok, strlen(ok), 100);
      }
      else if (strcmp((char*)rx_buffer, "MOTOR STOP") == 0)
      {
          // Немедленно останавливаем мотор
          motor_busy = 0;
          motor_continuous = 0;
          motor_steps_remaining = 0;
          // Выключаем драйвер, чтобы снизить нагрев в покое
          motor_enable(0);
          char ok[] = "OK\n";
          HAL_UART_Transmit(&huart2, (uint8_t*)ok, strlen(ok), 100);
      }
      else
      {
          char err[] = "ERROR\n";
          HAL_UART_Transmit(&huart2, (uint8_t*)err, strlen(err), 100);
      }
    }

    // =============================================================
    // УПРАВЛЕНИЕ СВЕТОДИОДОМ (мигание)
    // =============================================================
    if (led_blink_enabled)
    {
        uint32_t now = HAL_GetTick();
        if (now - last_toggle > 200)
        {
            last_toggle = now;
            HAL_GPIO_TogglePin(LD2_PIN_GPIO_Port, LD2_PIN_Pin);
        }
    }

    // =============================================================
    // УПРАВЛЕНИЕ ШАГОВЫМ МОТОРОМ (неблокирующее выполнение шагов)
    // =============================================================
    if (motor_busy && (motor_continuous || motor_steps_remaining > 0))
    {
        motor_step();

        // Задержка между шагами (микросекунды) — упрощённый вариант
        // через цикл. Теперь задержка разбита на маленькие куски,
        // чтобы команда MOTOR STOP могла прервать ожидание.
        if (motor_delay_us > 0)
        {
            const uint32_t CHUNK_US = 20; // проверяем cmd_received каждые ~20 мкс
            uint32_t remaining_us = motor_delay_us;
            while (remaining_us > 0 && !cmd_received)
            {
                uint32_t step_us = (remaining_us < CHUNK_US) ? remaining_us : CHUNK_US;
                volatile uint32_t count = step_us * 10; // приблизительно
                while (count--) { /* wait */ }
                remaining_us -= step_us;
            }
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

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV6;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/* (пусто) */
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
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
  /* (пусто) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
