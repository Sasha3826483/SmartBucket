#include "cpp_main.hpp"
#include "encoder.hpp"
#include "filter.hpp"
#include "main.h"
#include "motor.hpp"
#include "pid_controller.hpp"
#include "servo.hpp"
// #include "mlx90614.hpp"
// #include "testSensor.hpp"
#include <stdint.h> // Типы данных с фиксированной шириной


//-----------------------------------------------------------------------------//
// Таймеры
//-----------------------------------------------------------------------------//

// PWM Timer
extern TIM_HandleTypeDef htim1; // Моторы
// PID Timer
extern TIM_HandleTypeDef htim10; // ПИД регулятор и телеметрия
// Encoders Timers (32 bit)
extern TIM_HandleTypeDef htim2; // LB
extern TIM_HandleTypeDef htim5; // RF
// Encoders Timers (16 bit)
extern TIM_HandleTypeDef htim3; // LF
extern TIM_HandleTypeDef htim4; // RB

//-----------------------------------------------------------------------------//


//-----------------------------------------------------------------------------//
// Периферия
//-----------------------------------------------------------------------------//

// UART Timer
extern UART_HandleTypeDef huart2; // ESP32
// SPI
extern SPI_HandleTypeDef hspi1; // Luckfox
// ADC
// extern ADC_HandleTypeDef hadc1;
// MLX90614 по умолчанию использует 7-битный адрес 0x5A.
// extern I2C_HandleTypeDef hi2c1;

//-----------------------------------------------------------------------------//


//-----------------------------------------------------------------------------//
// Глобальные константы
//-----------------------------------------------------------------------------//

constexpr uint8_t g_UART_FRAME_START_1{0xAA}; // Первый байт синхрометки UART-кадра
constexpr uint8_t g_UART_FRAME_START_2{0x55}; // Второй байт синхрометки UART-кадра
constexpr uint8_t g_UART_COMMAND_PAYLOAD_SIZE{4}; // Размер полезной нагрузки команды UART от ESP32
constexpr uint8_t g_UART_TELEMETRY_FRAME_TYPE{0x20}; // Тип UART-кадра телеметрии для ESP32
constexpr uint8_t g_UART_TELEMETRY_PAYLOAD_SIZE{10}; // Размер полезной нагрузки UART-телеметрии
constexpr uint8_t g_UART_TELEMETRY_FRAME_SIZE{15}; // Полный размер UART-кадра телеметрии

constexpr uint32_t g_CONTROL_LINK_TIMEOUT_MS{300}; // Таймаут активного канала управления UART/SPI
constexpr float g_MAX_SPEED{176.0f}; // Максимальная скорость робота в об/мин
constexpr float g_MAX_MEASURED_SPEED{200.0f}; // Максимальная измеряемая скорость робота в об/мин (для фильтрации шумов)
constexpr float g_PID_OUTPUT_GAIN_SCALE{100.0f / g_MAX_SPEED}; // Масштабирует прежние коэффициенты в проценты ШИМ

constexpr uint32_t SERVO_MIN_PULSE_TICKS{500}; // Минимальное значение ШИМ для сервопривода в тиках таймера (соответствует 0 градусам)
constexpr uint32_t SERVO_MAX_PULSE_TICKS{2450}; // Максимальное значение ШИМ для сервопривода в тиках таймера (соответствует 180 градусам)
constexpr uint32_t SERVO_INITIAL_PULSE_TICKS{1500}; // Начальное значение ШИМ для сервопривода в тиках таймера (соответствует 90 градусам)
//-----------------------------------------------------------------------------//


//-----------------------------------------------------------------------------//
// Перечисления и структуры
//-----------------------------------------------------------------------------//

// Состояния приема кадра по UART
enum class UartFrameState : uint8_t {
  WaitStart1,     // Ожидание первого стартового байта кадра синхрометки 0xAA55
  WaitStart2,     // Ожидание второго стартового байта кадра синхрометки 0xAA55
  ReceivePayload, // Ожидание полезной нагрузки кадра
  WaitChecksum    // Ожидание контрольной суммы кадра
};

// Структура для хранения команды движения (vx, vy, vz)
struct MotionCommand {
  int16_t vx;
  int16_t vy;
  int16_t vz;
};

// Перечисление для обозначения позиции мотора
enum class MotorPosition : uint8_t { LF, RF, LB, RB };

// Функция для получения индекса мотора по его позиции
constexpr uint8_t motorIndex(MotorPosition position) {
  return static_cast<uint8_t>(position);
}

//-----------------------------------------------------------------------------//


//-----------------------------------------------------------------------------//
// Глобальные переменные
//-----------------------------------------------------------------------------//

// Приём команд от ESP по UART
uint8_t g_uartRxByte; // Байтовый буфер приёма UART-прерывания
uint8_t g_uartCommandPayload[g_UART_COMMAND_PAYLOAD_SIZE]; // Payload команды UART от ESP32
uint8_t g_uartPayloadIndex{0}; // Индекс следующего байта UART-payload
volatile UartFrameState g_uartFrameState{UartFrameState::WaitStart1}; // Состояние парсера UART
volatile bool g_controlCommandReady{false}; // Валидная команда из UART или SPI ожидает обработки

// Обмен данными с Luckfox по SPI
volatile uint8_t g_servoAngleDegrees{0}; // Последний угол сервопривода от Luckfox по SPI
uint8_t g_spiRxBytes[4]; // Буфер приёма текущего SPI-пакета
uint8_t g_spiTxBytes[4]; // Буфер ответа STM32 в SPI
volatile bool g_spiRxError{false}; // Ошибка запуска SPI-обмена

// Общее состояние управления
volatile uint32_t g_lastValidCommandTick{0}; // Время последней принятой команды по активному каналу
volatile bool g_autoModeEnabled{false}; // Активен ли автоматический режим управления
volatile bool g_pendingAutoModeEnabled{false}; // Запрошенное состояние Auto/Manual до применения
volatile bool g_controlUpdate{false}; // Флаг, указывающий, что пришло прерывание от таймера ПИД регулятора (TIM10) и требуется обновление управления моторами
volatile bool g_telemetryUpdate{false}; // Запрос отправки телеметрии от таймера
volatile bool g_resetPid{false}; // Запрос сброса ПИД-регуляторов

// Передача телеметрии на ESP по UART
volatile bool g_uartTxBusy{false}; // Передача телеметрии по UART ещё не завершена
uint8_t g_uartTelemetryTxBuffer[g_UART_TELEMETRY_FRAME_SIZE]; // Собираемый UART-кадр телеметрии

// Команды движения и параметры ПИД-регулятора
MotionCommand g_motion{}; // Текущая команда движения (vx, vy, vz) для робота
volatile MotionCommand g_pendingMotion{}; // Команда движения (vx, vy, vz), полученная из UART или SPI и ожидающая применения

// Коэффициенты масштабированы для прямого выхода ПИД в процентах ШИМ.
float g_Kp{1.0f * g_PID_OUTPUT_GAIN_SCALE};
float g_Ki{15.0f * g_PID_OUTPUT_GAIN_SCALE};
float g_Kd{0.01f * g_PID_OUTPUT_GAIN_SCALE};

//-----------------------------------------------------------------------------//


//-----------------------------------------------------------------------------//
// Фильтры
//-----------------------------------------------------------------------------//

// Фильтр для сглаживания измеренного напряжения батареи
AverageFilter<10> g_voltageAverageFilter;
IFilter *g_VoltageFilter = &g_voltageAverageFilter;

// Фильтры для сглаживания измеренной скорости каждого мотора
MedianFilter<3> g_speedMedianFilters[4];
IFilter *g_speedFilters[4]{&g_speedMedianFilters[0], &g_speedMedianFilters[1],
                           &g_speedMedianFilters[2], &g_speedMedianFilters[3]};

//-----------------------------------------------------------------------------//


//-----------------------------------------------------------------------------//
// Объекты периферии и исполнительных механизмов
//-----------------------------------------------------------------------------//

// Моторы робота с указанием таймера, канала ШИМ и пинов управления направлением
DC_Motor g_dcMotors[]{  DC_Motor{&htim1, TIM_CHANNEL_4, AIN1_LF_GPIO_Port, AIN1_LF_Pin,
                        AIN2_LF_GPIO_Port, AIN2_LF_Pin},

                        DC_Motor{&htim1, TIM_CHANNEL_3, AIN1_RF_GPIO_Port, AIN1_RF_Pin,
                        AIN2_RF_GPIO_Port, AIN2_RF_Pin},

                        DC_Motor{&htim1, TIM_CHANNEL_2, AIN1_LB_GPIO_Port, AIN1_LB_Pin,
                        AIN2_LB_GPIO_Port, AIN2_LB_Pin},

                        DC_Motor{&htim1, TIM_CHANNEL_1, AIN1_RB_GPIO_Port, AIN1_RB_Pin,
                        AIN2_RB_GPIO_Port, AIN2_RB_Pin}  };

// Серво-привод
Servo g_servo{&htim10, TIM_CHANNEL_1, SERVO_MAX_PULSE_TICKS,
              SERVO_MIN_PULSE_TICKS};

// Энкодеры и ПИД-регуляторы моторов
Encoder g_encoders[]{
    Encoder{&htim3, 0xFFFFU},     // LF, 0xFFFFU - 16 битный таймер
    Encoder{&htim5, 0xFFFFFFFFU}, // RF, 0xFFFFFFFFU - 32 битный таймер
    Encoder{&htim2, 0xFFFFFFFFU}, // LB, 0xFFFFFFFFU - 32 битный таймер
    Encoder{&htim4, 0xFFFFU}      // RB, 0xFFFFU - 16 битный таймер
};

// ПИД-регуляторы для управления скоростью каждого мотора
PIDController g_motorPidControllers[4]{
    PIDController{g_Kp, g_Ki, g_Kd, -100.0f, 100.0f, 100.0f},
    PIDController{g_Kp, g_Ki, g_Kd, -100.0f, 100.0f, 100.0f},
    PIDController{g_Kp, g_Ki, g_Kd, -100.0f, 100.0f, 100.0f},
    PIDController{g_Kp, g_Ki, g_Kd, -100.0f, 100.0f, 100.0f}};

//-----------------------------------------------------------------------------//


// Функция для ограничения значения в заданном диапазоне
float clampValue(float value, float minValue, float maxValue) {
  if (value > maxValue)
    return maxValue;
  if (value < minValue)
    return minValue;
  return value;
}

// Задаёт направление и коэффициент заполнения ШИМ в диапазоне -100..100%.
void applyMotorDutyCycle(DC_Motor &dcMotor, int16_t signedDutyCyclePercent) {
  signedDutyCyclePercent =
      clampValue(signedDutyCyclePercent, int16_t{-100}, int16_t{100});

  if (signedDutyCyclePercent > 0) {
    dcMotor.setDirection(MotorDirection::FORWARD);
    dcMotor.setDutyCyclePercent(static_cast<uint8_t>(signedDutyCyclePercent));
  } else if (signedDutyCyclePercent < 0) {
    dcMotor.setDirection(MotorDirection::BACKWARD);
    dcMotor.setDutyCyclePercent(static_cast<uint8_t>(-signedDutyCyclePercent));
  } else {
    dcMotor.stop();
  }
}

// Обновляет управление моторами по команде движения и измеренной скорости.
void updateMotorControl() {

  // Вычисляем прошедшее время с момента последнего обновления управления в секундах
  static uint32_t lastControlTick{HAL_GetTick()};
  const uint32_t now{HAL_GetTick()};
  uint32_t elapsedMs{now - lastControlTick};
  if (elapsedMs == 0U)
    elapsedMs = 20U;
  const float controlDtSeconds{float(elapsedMs) / 1000.0f};
  lastControlTick = now;

  // Массив для хранения измеренной скорости каждого мотора в об/мин
  float measureSpeed[4]{};

  // Переводим дельты энкодеров в обороты в минуту.
  // Здесь 44 - количество импульсов на оборот, 56 - редуктор, 60 - перевод в минуты.
  measureSpeed[motorIndex(MotorPosition::LF)] =
      float(-g_encoders[motorIndex(MotorPosition::LF)].readDelta()) /
      controlDtSeconds / 44 / 56 * 60;
  measureSpeed[motorIndex(MotorPosition::RF)] =
      float(g_encoders[motorIndex(MotorPosition::RF)].readDelta()) /
      controlDtSeconds / 44 / 56 * 60;
  measureSpeed[motorIndex(MotorPosition::LB)] =
      float(-g_encoders[motorIndex(MotorPosition::LB)].readDelta()) /
      controlDtSeconds / 44 / 56 * 60;
  measureSpeed[motorIndex(MotorPosition::RB)] =
      float(g_encoders[motorIndex(MotorPosition::RB)].readDelta()) /
      controlDtSeconds / 44 / 56 * 60;

  // Фильтруем измеренные скорости каждого мотора, чтобы уменьшить шумы и выбросы
  for (uint8_t i = 0; i < 4; ++i) {
    measureSpeed[i] = clampValue(measureSpeed[i], -g_MAX_MEASURED_SPEED,
                                 g_MAX_MEASURED_SPEED);
    measureSpeed[i] = g_speedFilters[i]->update(measureSpeed[i]);
  }

  // Вычисляем уставочные скорости каждого мотора в процентах от максимальной скорости на основе команды движения (vx, vy, vz)
  int16_t targetSpeed[4]{}; 
  // Вычисляем уставочные скорости каждого мотора с учетом кинематики mecanum-колес в процентах от максимальной скорости
  targetSpeed[motorIndex(MotorPosition::LF)] =
      g_motion.vy + g_motion.vx - g_motion.vz;
  targetSpeed[motorIndex(MotorPosition::RF)] =
      g_motion.vy - g_motion.vx + g_motion.vz;
  targetSpeed[motorIndex(MotorPosition::LB)] =
      g_motion.vy - g_motion.vx - g_motion.vz;
  targetSpeed[motorIndex(MotorPosition::RB)] =
      g_motion.vy + g_motion.vx + g_motion.vz;

  // Преобразуем уставочные скорости в об/мин для ПИД-регулятора и сбрасываем фильтры, если уставка равна нулю
  float targetSpeedForPID[4]{};
  
  for (uint8_t i = 0; i < 4; ++i) {
    targetSpeedForPID[i] = (float(targetSpeed[i]) / 100) * g_MAX_SPEED;
    if (targetSpeedForPID[i] == 0.0f)
      g_speedFilters[i]->reset();
  }

  // Вычисляем выход ПИД-регулятора для каждого мотора в процентах ШИМ
  float pidDutyCyclePercentOutput[4]{};

  pidDutyCyclePercentOutput[motorIndex(MotorPosition::LF)] =
      g_motorPidControllers[motorIndex(MotorPosition::LF)].update(
          targetSpeedForPID[motorIndex(MotorPosition::LF)],
          measureSpeed[motorIndex(MotorPosition::LF)], controlDtSeconds);

  pidDutyCyclePercentOutput[motorIndex(MotorPosition::RF)] =
      g_motorPidControllers[motorIndex(MotorPosition::RF)].update(
          targetSpeedForPID[motorIndex(MotorPosition::RF)],
          measureSpeed[motorIndex(MotorPosition::RF)], controlDtSeconds);

  pidDutyCyclePercentOutput[motorIndex(MotorPosition::LB)] =
      g_motorPidControllers[motorIndex(MotorPosition::LB)].update(
          targetSpeedForPID[motorIndex(MotorPosition::LB)],
          measureSpeed[motorIndex(MotorPosition::LB)], controlDtSeconds);

  pidDutyCyclePercentOutput[motorIndex(MotorPosition::RB)] =
      g_motorPidControllers[motorIndex(MotorPosition::RB)].update(
          targetSpeedForPID[motorIndex(MotorPosition::RB)],
          measureSpeed[motorIndex(MotorPosition::RB)], controlDtSeconds);

  // Применяем вычисленные значения ШИМ к каждому мотору
  for (uint8_t i = 0; i < 4; ++i)
    applyMotorDutyCycle(g_dcMotors[i], pidDutyCyclePercentOutput[i]);
}

// Прерывание таймера для обновления управления и телеметрии, а также сброса ПИД
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
  if (htim == &htim10) {
    g_controlUpdate = true; // Флаг обновления управления (TIM10)
 
    static uint16_t telemetryCycleNumber{0}; // Счётчик циклов для обновления телеметрии
    // Каждые 20 циклов (400 мс) устанавливаем флаг обновления телеметрии
    if (++telemetryCycleNumber >= 20) {
      g_telemetryUpdate = true;
      telemetryCycleNumber = 0;
    }

    // Каждые 400 циклов (8 секунд) устанавливаем флаг сброса ПИД-регуляторов
    static uint16_t pidResetCycleNumber{0};
    if (++pidResetCycleNumber >= 400) {
      g_resetPid = true;
      pidResetCycleNumber = 0;
    }
  }
}

// Прерывание UART для приема данных от ESP32
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart != &huart2)
    return;

  uint8_t byte = g_uartRxByte;
  static uint8_t checksum = 0;

  if (g_uartFrameState == UartFrameState::WaitStart1) {
    if (byte == g_UART_FRAME_START_1)
      g_uartFrameState = UartFrameState::WaitStart2;
  } else if (g_uartFrameState == UartFrameState::WaitStart2) {
    if (byte == g_UART_FRAME_START_2) {
      g_uartFrameState = UartFrameState::ReceivePayload;
      g_uartPayloadIndex = 0;
      checksum = 0;
    } else {
      g_uartFrameState = UartFrameState::WaitStart1;
    }
  } else if (g_uartFrameState == UartFrameState::ReceivePayload) {
    g_uartCommandPayload[g_uartPayloadIndex++] = byte;
    checksum ^= byte;
    if (g_uartPayloadIndex == g_UART_COMMAND_PAYLOAD_SIZE)
      g_uartFrameState = UartFrameState::WaitChecksum;
  } else {
    // Проверяем контрольную сумму и валидность команды 
    if (byte == checksum && g_uartCommandPayload[3] <= 1) {
      if (!g_controlCommandReady) {
        // Запрошен ли автоматический режим управления от Luckfox по SPI
        bool requestedAutoMode = g_uartCommandPayload[3] == 1;

        // Если режим управления изменился, обновляем флаг и команду движения
        if (!requestedAutoMode || requestedAutoMode != g_autoModeEnabled) {
          g_pendingAutoModeEnabled = requestedAutoMode;

          // Если включен автоматический режим, обнуляем команду движения
          if (requestedAutoMode) {
            g_pendingMotion.vx = 0;
            g_pendingMotion.vy = 0;
            g_pendingMotion.vz = 0;
          } else {
            // Если включен ручной режим, обновляем команду движения из UART-payload
            g_pendingMotion.vx = (int8_t)g_uartCommandPayload[0];
            g_pendingMotion.vy = (int8_t)g_uartCommandPayload[1];
            g_pendingMotion.vz = (int8_t)-g_uartCommandPayload[2];
          }

		      // Обновляем тик последнего валидного кадра и устанавливаем флаг готовности кадра
          g_lastValidCommandTick = HAL_GetTick();
          g_controlCommandReady = true;
        }
      }
    }

    g_uartFrameState = UartFrameState::WaitStart1; // Возвращаемся к ожиданию начала кадра
  }

  // Продолжаем принимать следующий байт по UART
  HAL_UART_Receive_IT(&huart2, &g_uartRxByte, 1);
}

// Прерывание SPI для завершения обмена данными с Luckfox
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi) {
  if (hspi != &hspi1)
    return;

  g_servoAngleDegrees = g_spiRxBytes[0];

  // Если активен режим управления SPI и нет готовой команды, обновляем команду движения из принятых байтов SPI
  if (g_autoModeEnabled && !g_controlCommandReady) {
    g_lastValidCommandTick = HAL_GetTick();
    g_pendingMotion.vx = static_cast<int8_t>(g_spiRxBytes[1]);
    g_pendingMotion.vy = static_cast<int8_t>(g_spiRxBytes[2]);
    g_pendingMotion.vz = -(static_cast<int8_t>(g_spiRxBytes[3]));
    g_controlCommandReady = true;
  }

  g_spiTxBytes[0] = g_autoModeEnabled ? 1U : 0U; // 0 - ручной режим, 1 - автоматический режим
  // Запускаем следующий обмен данными по SPI с Luckfox
  HAL_SPI_TransmitReceive_IT(&hspi1, g_spiTxBytes, g_spiRxBytes, 4);
}

// Обработчик ошибки SPI, устанавливает флаг ошибки приема данных по SPI.
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi) {
  if (hspi == &hspi1)
    g_spiRxError = true;
}

// Функция для отправки телеметрии на ESP32 через UART
void sendUartTelemetryFrame() {
  // Если передача телеметрии уже идет или мы находимся в процессе приема полезной нагрузки, выходим из функции
  if (g_uartTxBusy || g_uartFrameState == UartFrameState::ReceivePayload)
    return;

  uint8_t *p = g_uartTelemetryTxBuffer; // Указатель на текущую позицию в буфере передачи

  // Формируем кадр телеметрии для отправки на ESP32
  *p++ = g_UART_FRAME_START_1;
  *p++ = g_UART_FRAME_START_2;
  *p++ = g_UART_TELEMETRY_FRAME_TYPE;
  *p++ = g_UART_TELEMETRY_PAYLOAD_SIZE;

  // Лямбда-функция для добавления 16-битного значения в буфер передачи в формате little-endian
  auto appendInt16 = [&](int16_t value) {
    *p++ = static_cast<uint8_t>(value & 0xFF); // Первые 8 бит (младший байт)
    *p++ = static_cast<uint8_t>((value >> 8) & 0xFF); // Следующие 8 бит (старший байт)
  };

  // Добавляем измеренные скорости каждого мотора в буфер передачи
  for (uint8_t i = 0; i < 4; ++i) {
    appendInt16(static_cast<int16_t>(g_motorPidControllers[i].getMeasureSpeed()));
  }

  // Добавляем режим управления: 0x01 - ручной режим, 0x02 - автоматический режимв.
  *p++ = g_autoModeEnabled ? 0x02 : 0x01; 

  // Добавляем угол сервопривода, полученный от Luckfox по SPI.
  *p++ = g_servoAngleDegrees;

  // Вычисляем контрольную сумму для кадра телеметрии, начиная с третьего байта (индекс 2) до 
  // текущей позиции указателя p, исключая последний байт, который будет контрольной суммой.
  uint8_t checksum = 0;
  for (uint8_t i = 2; i < (g_UART_TELEMETRY_FRAME_SIZE - 1); ++i)
    checksum ^= g_uartTelemetryTxBuffer[i];
  // Добавляем контрольную сумму в буфер передачи
  *p++ = checksum;

  // Устанавливаем флаг, что передача телеметрии по UART началась
  g_uartTxBusy = true;

  // Отправляем сформированный кадр телеметрии на ESP32 через UART в прерывании
  HAL_UART_Transmit_IT(&huart2, g_uartTelemetryTxBuffer, g_UART_TELEMETRY_FRAME_SIZE);
}

// Прерывание UART для завершения передачи
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart == &huart2)
    g_uartTxBusy = false;
}

// Прерывание АЦП для завершения преобразования
  // void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc) {
  //	if (hadc == &hadc1) {
  //		// Получаем значение напряжения батареи из АЦП
  //		uint32_t adcValue = HAL_ADC_GetValue(hadc);
  //		// Преобразуем значение АЦП в напряжение (в вольтах)
  //		float batteryVoltage = (adcValue / 4095.0f) * 3.3f;
  //		// С учетом резистивного делителя за 100% считаем
  // напряжение 2.7V 		batteryVoltage = (batteryVoltage / 2.7f) *
  // 100.0f;
  //	}
//}

void cpp_main(void) {

  //-----------------------------------------------------------------------------//
  // Инициализация исполнительных механизмов и датчиков
  //-----------------------------------------------------------------------------//

  // Инициализация моторов и энкодеров
  for (uint8_t i = 0; i < 4; ++i) {
    if (g_dcMotors[i].init() != HAL_OK)
      Error_Handler();
    
    if (g_encoders[i].init() != HAL_OK)
      Error_Handler();
  }

  // Инициализация сервопривода
  if (g_servo.init(SERVO_INITIAL_PULSE_TICKS) != HAL_OK)
    Error_Handler();

  //-----------------------------------------------------------------------------//


  //-----------------------------------------------------------------------------//
  // Инициализация периферии и запуск прерываний
  //-----------------------------------------------------------------------------//

  // Формируем пакет данных для отправки в Luckfox по SPI. Первый байт указывает режим управления: 0 - ручной режим, 1 - автоматический режим. Остальные байты заполняются нулями.
  g_spiTxBytes[0] = g_autoModeEnabled ? 1U : 0U; // 0 - ручной режим, 1 - автоматический режим
  for (int i = 1; i < 4; ++i)
    g_spiTxBytes[i] = 0;

  // Запускаем обмен данными по SPI с Luckfox в прерывании
  HAL_SPI_TransmitReceive_IT(&hspi1, g_spiTxBytes, g_spiRxBytes, 4);
  // Запускаем таймер для работы ШИМ
  HAL_TIM_Base_Start_IT(&htim1);
  // Запускаем таймер для обработки данных с энкодера
  HAL_TIM_Base_Start_IT(&htim10);
  // Начинаем принимать данные по UART в прерывании
  HAL_UART_Receive_IT(&huart2, &g_uartRxByte, 1);
  // Запускаем АЦП для измерения напряжения батареи
  //	HAL_ADC_Start(&hadc1);

  //-----------------------------------------------------------------------------//


  // Инициализация времени последнего валидного кадра управления
  g_lastValidCommandTick = HAL_GetTick();

  while (1) {

    // Если произошла ошибка SPI, вызываем обработчик ошибки
    if (g_spiRxError)
      Error_Handler();

    bool updateControl{false};
    bool updateTelemetry{false}; // Флаг для обновления данных телеметрии в esp32


    //-----------------------------------------------------------------------------//
    // Обновление состояния управления и телеметрии в критической секции с 
    // выключенными прерываниями, чтобы избежать гонок данных
    //-----------------------------------------------------------------------------//

    __disable_irq();

    // Если пришла новая команда управления, применяем её и сбрасываем флаг готовности команды
    if (g_controlCommandReady) {
      if (g_autoModeEnabled != g_pendingAutoModeEnabled) {
        for (uint8_t i = 0; i < 4; ++i)
          g_motorPidControllers[i].reset();
      }
      g_autoModeEnabled = g_pendingAutoModeEnabled;
      g_motion.vx = g_pendingMotion.vx;
      g_motion.vy = g_pendingMotion.vy;
      g_motion.vz = g_pendingMotion.vz;
      g_controlCommandReady = false;
    }

    // Если пришло прерывание от таймера ПИД-регулятора, устанавливаем флаг для обновления управления
    if (g_controlUpdate) {
      g_controlUpdate = false; // Сбрасываем флаг, чтобы не обрабатывать его повторно
      updateControl = true;
    }

    // Если пришло прерывание от таймера телеметрии, устанавливаем флаг
    if (g_telemetryUpdate) {
      g_telemetryUpdate = false;
      updateTelemetry = true;
    }

    __enable_irq();

    //-----------------------------------------------------------------------------//


    //		if (updateTelemetry) {
      //			g_temperatureSensorReady =
      //				g_temperatureSensor.readObjectTemperature(
      //					g_objectTemperatureCelsius) == HAL_OK;
      //			g_testSensor.readTest(g_testValue);
    //		}

    // Если пришел флаг обновления управления, применяем команды к моторам и сервоприводу
    if (updateControl) {
      g_servo.setAngle(g_servoAngleDegrees);
      updateMotorControl();
    }

    // Если пришел флаг обновления телеметрии, отправляем кадр телеметрии на ESP32
    if (updateTelemetry)
      sendUartTelemetryFrame();

    // Если прошло больше 300 мс с момента последнего валидного кадра,
    // останавливаем моторы и сбрасываем ПИД регуляторы
    if (HAL_GetTick() - g_lastValidCommandTick > g_CONTROL_LINK_TIMEOUT_MS) {
      g_motion.vx = 0;
      g_motion.vy = 0;
      g_motion.vz = 0;
      g_pendingMotion.vx = 0;
      g_pendingMotion.vy = 0;
      g_pendingMotion.vz = 0;
      g_controlCommandReady = false;
    }

    // Если пришел флаг сброса ПИД регулятора, уставка ноль и обратная связь
    // тоже ноль, сбрасываем ПИД регуляторы
    if (  g_resetPid && 

          g_motion.vx == 0 && 
          g_motion.vy == 0 &&
          g_motion.vz == 0 &&

          g_encoders[motorIndex(MotorPosition::LF)].readDelta() == 0 &&
          g_encoders[motorIndex(MotorPosition::RF)].readDelta() == 0 &&
          g_encoders[motorIndex(MotorPosition::LB)].readDelta() == 0 &&
          g_encoders[motorIndex(MotorPosition::RB)].readDelta() == 0 ) {

      g_resetPid = false;

      // Сбрасываем ПИД-регуляторы для всех моторов
      for (uint8_t i = 0; i < 4; ++i) {
        g_motorPidControllers[i].reset();
      }
    }
  }
}
