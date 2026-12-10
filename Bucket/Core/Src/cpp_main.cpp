#include "cpp_main.hpp"
#include "encoder.hpp"
#include "filter.hpp"
#include "main.h"
#include "motor.hpp"
#include "pid_controller.hpp"
#include "servo.hpp"
// #include "mlx90614.hpp"
// #include "testSensor.hpp"
#include <stdint.h>

// PWM Timer
extern TIM_HandleTypeDef htim1;

// PID Timer
extern TIM_HandleTypeDef htim10;

// Encoders Timers (32 bit)
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim5;

// Encoders Timers (16 bit)
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;

// UART Timer
extern UART_HandleTypeDef huart2;

// SPI
extern SPI_HandleTypeDef hspi1;

// ADC
// extern ADC_HandleTypeDef hadc1;

// MLX90614 по умолчанию использует 7-битный адрес 0x5A.
// extern I2C_HandleTypeDef hi2c1;

// Константы и настройки
#define g_FRAME_START_1 0xAA
#define g_FRAME_START_2 0x55
#define g_FRAME_PAYLOAD_SIZE 4
#define g_FRAME_TYPE_TELEMETRY 0x20
#define g_FRAME_TELEMETRY_PAYLOAD_SIZE 10 // Размер полезной нагрузки кадра телеметрии (10 байт: 4 скорости моторов по 2 байта, статус и угол сервопривода)
#define g_TELEMETRY_FRAME_SIZE 15 // Размер кадра телеметрии (15 байт: 2 стартовых байта, тип кадра, длина полезной нагрузки, 10 байт полезной нагрузки, контрольная сумма)
#define g_COMMUNICATION_TIMEOUT_MS 300
#define g_MAX_SPEED 176
#define g_MAX_MEASURED_SPEED 300.0f

// Состояния приема кадра
enum class FrameState : uint8_t {
  WaitStart1,     // Ожидание первого стартового байта кадра синхрометки 0xAA55
  WaitStart2,     // Ожидание второго стартового байта кадра синхрометки 0xAA55
  ReceivePayload, // Ожидание полезной нагрузки кадра
  WaitChecksum    // Ожидание контрольной суммы кадра
};

// Переменные для UART приема данных
volatile uint8_t g_rxByte; // Переменная для хранения принятого байта по UART
volatile uint8_t g_spiTestBytes[4];
uint8_t g_spiRxBytes[4];
uint8_t g_spiTxBytes[4];
volatile bool g_spiRxError{false};
volatile uint8_t
    g_framePayload[g_FRAME_PAYLOAD_SIZE]; // Буфер для хранения полезной
                                          // нагрузки кадра
volatile uint8_t g_frameIndex{0};         // Индекс текущего байта в кадре
volatile FrameState g_frameState{
    FrameState::WaitStart1};       // Состояние приема кадра
volatile bool g_frameReady{false}; // Флаг готовности кадра
volatile uint32_t g_lastValidFrameTick{
    0}; // Тик последнего действительного кадра
volatile bool g_autoControlEnabled{
    false}; // false - ESP/UART, true - Luckfox/SPI
volatile bool g_pendingAutoControlEnabled{
    false};                           // Флаг для переключения режима управления
volatile bool g_controlUpdate{false}; // Флаг обновления управления
volatile bool g_telemetryUpdate{
    false}; // Флаг обновления телеметрии для отправки данных на ESP32
volatile bool g_resetPid{false}; // Флаг сброса ПИД регулятора

// Переменные для управления скоростью и ПИД регулятора
static float g_controlDt{0.01f};

// Фильтры для сглаживания напряжения и скорости
AverageFilter<10> g_voltageAverageFilter;
IFilter *g_VoltageFilter = &g_voltageAverageFilter;

// Объект для работы с инфракрасным термометром MLX90614 через интерфейс I2C
// MLX90614 g_temperatureSensor{&hi2c1};
// Переменные для хранения температуры окружающей среды и объекта в градусах
// Цельсия
// float g_objectTemperatureCelsius{0.0f};
// Флаг готовности датчика температуры
// volatile bool g_temperatureSensorReady{false};

// testI2C g_testSensor{&hi2c1};
// float g_testValue{0.0f};

// Фильтры для сглаживания скорости каждого мотора
MedianFilter<3> g_speedMedianFilters[4];
IFilter *g_speedFilters[4]{&g_speedMedianFilters[0], &g_speedMedianFilters[1],
                           &g_speedMedianFilters[2], &g_speedMedianFilters[3]};

// ПИД-параметры для настройки ПИД регулятора через
float g_Kp{1.0f}, g_Ki{15.0f}, g_Kd{0.01f};

// Структура для хранения команды движения
struct MotionCommand {
  int16_t vx;
  int16_t vy;
  int16_t vz;
};

// Глобальные переменные для хранения текущей и ожидаемой команды движения
MotionCommand
    g_motion{}; // Текущая команда движения, которая применяется к моторам
volatile MotionCommand
    g_pendingMotion{}; // Ожидаемая команда движения, которая будет

// Перечисление для определения позиции мотора
enum MotorPosition { MOTOR_LF, MOTOR_RF, MOTOR_LB, MOTOR_RB };

// Массив объектов каждого мотора
Motor g_motors[]{Motor{&htim1, TIM_CHANNEL_4, AIN1_LF_GPIO_Port, AIN1_LF_Pin,
                       AIN2_LF_GPIO_Port, AIN2_LF_Pin},

                 Motor{&htim1, TIM_CHANNEL_3, AIN1_RF_GPIO_Port, AIN1_RF_Pin,
                       AIN2_RF_GPIO_Port, AIN2_RF_Pin},

                 Motor{&htim1, TIM_CHANNEL_2, AIN1_LB_GPIO_Port, AIN1_LB_Pin,
                       AIN2_LB_GPIO_Port, AIN2_LB_Pin},

                 Motor{&htim1, TIM_CHANNEL_1, AIN1_RB_GPIO_Port, AIN1_RB_Pin,
                       AIN2_RB_GPIO_Port, AIN2_RB_Pin}};

constexpr uint32_t SERVO_MIN_PULSE_TICKS{500};
constexpr uint32_t SERVO_MAX_PULSE_TICKS{2450};
constexpr uint32_t SERVO_INITIAL_PULSE_TICKS{1500};

uint8_t testAngle{0};

Servo g_servo{PwmOutput{&htim10, TIM_CHANNEL_1}, SERVO_MAX_PULSE_TICKS,
              SERVO_MIN_PULSE_TICKS};

// Массив объектов каждого энкодера
Encoder g_encoders[]{
    Encoder{&htim3, 0xFFFFU},     // LF
    Encoder{&htim5, 0xFFFFFFFFU}, // RF
    Encoder{&htim2, 0xFFFFFFFFU}, // LB
    Encoder{&htim4, 0xFFFFU}      // RB
};

// Массив ПИД контроллеров для каждого мотора
PIDController g_pidControllers[4]{
    PIDController{g_Kp, g_Ki, g_Kd, -176.0f, 176.0f, 100.0f},
    PIDController{g_Kp, g_Ki, g_Kd, -176.0f, 176.0f, 100.0f},
    PIDController{g_Kp, g_Ki, g_Kd, -176.0f, 176.0f, 100.0f},
    PIDController{g_Kp, g_Ki, g_Kd, -176.0f, 176.0f, 100.0f}};

// Функция для ограничения значения в заданном диапазоне
float clampValue(float value, float minValue, float maxValue) {
  if (value > maxValue)
    return maxValue;
  if (value < minValue)
    return minValue;
  return value;
}

// Функция для задания скорости и направления вращения мотора
void applyMotorSpeed(Motor &motor, int16_t speed) {
  speed = clampValue(speed, int16_t{-100}, int16_t{100});
  if (speed > 0) {
    motor.setDirection(MotorDirection::FORWARD);
    motor.setSpeed((uint8_t)speed);
  } else if (speed < 0) {
    motor.setDirection(MotorDirection::BACKWARD);
    motor.setSpeed((uint8_t)-speed);
  } else {
    motor.stop();
  }
}

// Функция для применения команды движения (vx, vy, vz) к каждому мотору с
// учетом ПИД регулятора
void applyMotion() {
  float measureSpeed[4]{};

  // Переводим дельты энкодеров в обороты в минуту.
  // Здесь 44 - количество импульсов на оборот, 56 - редуктор, 60 - перевод в
  // минуты.
  measureSpeed[MOTOR_LF] =
      float(-g_encoders[MOTOR_LF].readDelta()) / g_controlDt / 44 / 56 * 60;
  measureSpeed[MOTOR_RF] =
      float(g_encoders[MOTOR_RF].readDelta()) / g_controlDt / 44 / 56 * 60;
  measureSpeed[MOTOR_LB] =
      float(-g_encoders[MOTOR_LB].readDelta()) / g_controlDt / 44 / 56 * 60;
  measureSpeed[MOTOR_RB] =
      float(g_encoders[MOTOR_RB].readDelta()) / g_controlDt / 44 / 56 * 60;

  for (uint8_t i = 0; i < 4; ++i) {
    measureSpeed[i] = clampValue(measureSpeed[i], -g_MAX_MEASURED_SPEED,
                                 g_MAX_MEASURED_SPEED);
    measureSpeed[i] = g_speedFilters[i]->update(measureSpeed[i]);
  }

  // Вычисляем уставочные скорости для каждого мотора на основе команды движения
  // (vx, vy, vz)
  int16_t targetSpeed[4]{};
  targetSpeed[MOTOR_LF] = g_motion.vy + g_motion.vx - g_motion.vz;
  targetSpeed[MOTOR_RF] = g_motion.vy - g_motion.vx + g_motion.vz;
  targetSpeed[MOTOR_LB] = g_motion.vy - g_motion.vx - g_motion.vz;
  targetSpeed[MOTOR_RB] = g_motion.vy + g_motion.vx + g_motion.vz;

  // Инициализируем уставочные значения скорости в об/мин
  float targetSpeedForPID[4]{};
  for (uint8_t i = 0; i < 4; ++i) {
    targetSpeedForPID[i] = (float(targetSpeed[i]) / 100) * g_MAX_SPEED;
    if (targetSpeedForPID[i] == 0.0f)
      g_speedFilters[i]->reset();
  }

  float pidOuts[4]{};
  // Вычисляем выход ПИД регулятора и применяем его к мотору. Пид-регулятор
  // работает в об/мин, поэтому нормируем его к диапазону [-100, 100], т.к.
  // моторы управляются в процентах от максимальной скорости
  pidOuts[MOTOR_LF] =
      (g_pidControllers[MOTOR_LF].update(targetSpeedForPID[MOTOR_LF],
                                         measureSpeed[MOTOR_LF], g_controlDt) /
       g_MAX_SPEED) *
      100;
  pidOuts[MOTOR_RF] =
      (g_pidControllers[MOTOR_RF].update(targetSpeedForPID[MOTOR_RF],
                                         measureSpeed[MOTOR_RF], g_controlDt) /
       g_MAX_SPEED) *
      100;
  pidOuts[MOTOR_LB] =
      (g_pidControllers[MOTOR_LB].update(targetSpeedForPID[MOTOR_LB],
                                         measureSpeed[MOTOR_LB], g_controlDt) /
       g_MAX_SPEED) *
      100;
  pidOuts[MOTOR_RB] =
      (g_pidControllers[MOTOR_RB].update(targetSpeedForPID[MOTOR_RB],
                                         measureSpeed[MOTOR_RB], g_controlDt) /
       g_MAX_SPEED) *
      100;
  for (uint8_t i = 0; i < 4; ++i)
    applyMotorSpeed(g_motors[i], pidOuts[i]);
}

// Прерывание таймера для обновления управления и телеметрии, а также сброса ПИД
// регулятора
extern "C" void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
  if (htim == &htim10) {

    // Устанавливаем флаг обновления управления в каждом прерывании таймера ПИД
    // регулятора (TIM10)
    g_controlUpdate = true;

    static uint16_t telemetryCycleNumber{0};
    // Каждые 10 циклов (100 мс) устанавливаем флаг обновления телеметрии для
    // отправки данных на ESP32
    if (++telemetryCycleNumber >= 10) {
      g_telemetryUpdate = true;
      telemetryCycleNumber = 0;
    }

    // Сбрасываем PID, если уставка ноль и обратная связь тоже ноль (чтобы
    // избежать накопления интегральной ошибки)
    static uint16_t pidResetCycleNumber{0};
    if (++pidResetCycleNumber >= 200) {
      g_resetPid = true;
      pidResetCycleNumber = 0;
    }
  }
}

// Прерывание UART для приема данных от ESP32
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart != &huart2)
    return;

  uint8_t byte = g_rxByte;
  static uint8_t checksum = 0;

  if (g_frameState == FrameState::WaitStart1) {
    if (byte == g_FRAME_START_1)
      g_frameState = FrameState::WaitStart2;
  } else if (g_frameState == FrameState::WaitStart2) {
    if (byte == g_FRAME_START_2) {
      g_frameState = FrameState::ReceivePayload;
      g_frameIndex = 0;
      checksum = 0;
    } else {
      g_frameState = FrameState::WaitStart1;
    }
  } else if (g_frameState == FrameState::ReceivePayload) {
    g_framePayload[g_frameIndex++] = byte;
    checksum ^= byte;
    if (g_frameIndex == g_FRAME_PAYLOAD_SIZE)
      g_frameState = FrameState::WaitChecksum;
  } else {
	// Странная проверка режима (наверное, надо убрать)
    if (byte == checksum && g_framePayload[3] <= 1) {
      if (!g_frameReady) {
        bool requestedAutoMode = g_framePayload[3] == 1;
		// Если режим управления изменился, обновляем флаг и команду движения
        if (!requestedAutoMode || requestedAutoMode != g_autoControlEnabled) {
          g_pendingAutoControlEnabled = requestedAutoMode;
		  // Если включен автоматический режим, обнуляем команду движения
          if (requestedAutoMode) {
            g_pendingMotion.vx = 0;
            g_pendingMotion.vy = 0;
            g_pendingMotion.vz = 0;
          } else {
			// Если включен ручной режим, обновляем команду движения из полезной нагрузки кадра
            g_pendingMotion.vx = (int8_t)g_framePayload[0];
            g_pendingMotion.vy = (int8_t)g_framePayload[1];
            g_pendingMotion.vz = (int8_t)-g_framePayload[2];
          }
		  // Обновляем тик последнего валидного кадра и устанавливаем флаг готовности кадра
          g_lastValidFrameTick = HAL_GetTick();
          g_frameReady = true;
        }
      }
    }
    g_frameState = FrameState::WaitStart1;
  }

  // Продолжаем принимать следующий байт по UART
  HAL_UART_Receive_IT(&huart2, (uint8_t *)&g_rxByte, 1);
}

void prepareSpiResponse() {
  // В байте MISO 0 передаём режим: 0 — ручной, 1 — Auto.
  g_spiTxBytes[0] = g_autoControlEnabled ? 1U : 0U;
  g_spiTxBytes[1] = 0;
  g_spiTxBytes[2] = 0;
  g_spiTxBytes[3] = 0;
}

void startSpiExchange() {
  prepareSpiResponse();
  if (HAL_SPI_TransmitReceive_IT(&hspi1, g_spiTxBytes, g_spiRxBytes, 4) !=
      HAL_OK)
    g_spiRxError = true;
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi) {
  if (hspi != &hspi1)
    return;

  for (int i{0}; i < 4; ++i)
    g_spiTestBytes[i] = g_spiRxBytes[i];

  if (g_autoControlEnabled && !g_frameReady) {
    g_lastValidFrameTick = HAL_GetTick();
    g_pendingMotion.vx = static_cast<int8_t>(g_spiRxBytes[1]);
    g_pendingMotion.vy = static_cast<int8_t>(g_spiRxBytes[2]);
    g_pendingMotion.vz = -(static_cast<int8_t>(g_spiRxBytes[3]));
    g_frameReady = true;
  }

  startSpiExchange();
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi) {
  if (hspi == &hspi1)
    g_spiRxError = true;
}

// Переменная для хранения состояния передачи телеметрии по UART
volatile bool g_txBusy = false;
// Буфер для передачи телеметрии по UART
uint8_t g_txBuff[g_TELEMETRY_FRAME_SIZE];

// Функция для отправки телеметрии на ESP32 через UART
void sendTelemetryFrame() {
  // Если передача телеметрии уже идет или мы находимся в процессе приема кадра,
  // выходим
  if (g_txBusy || g_frameState == FrameState::ReceivePayload)
    return;

  uint8_t *p = g_txBuff; // Указатель на текущую позицию в буфере передачи

  // Формируем стартовый кадр телеметрии: синхрометка, тип кадра, длина полезной
  // нагрузки
  *p++ = 0xAA;
  *p++ = 0x55;
  *p++ = g_FRAME_TYPE_TELEMETRY;
  *p++ = g_FRAME_TELEMETRY_PAYLOAD_SIZE;

  // Лямбда-функция для добавления 16-битного значения в буфер передачи
  auto appendInt16 = [&](int16_t value) {
    *p++ = static_cast<uint8_t>(value & 0xFF);
    *p++ = static_cast<uint8_t>((value >> 8) & 0xFF);
  };

  // Добавляем измеренные скорости каждого мотора в буфер передачи
  for (uint8_t i = 0; i < 4; ++i) {
    appendInt16(static_cast<int16_t>(g_pidControllers[i].getMeasureSpeed()));
  }

  // Добавляем статус робота и режим управления:
  // 0x01 - ручной режим ESP/UART, 0x02 - автоматический режим Luckfox/SPI.
  *p++ = g_autoControlEnabled ? 0x02 : 0x01;

  // Добавляем угол сервопривода, полученный от Luckfox по SPI.
  // Servo::setAngle ограничивает угол диапазоном 0..180 градусов.
  uint8_t servoAngle = g_spiTestBytes[0];
  if (servoAngle > 180)
    servoAngle = 180;
  *p++ = servoAngle;

  // Вычисляем контрольную сумму для кадра телеметрии и добавляем ее в буфер
  // передачи
  uint8_t checksum = 0;
  for (uint8_t i = 2; i < static_cast<uint8_t>(p - g_txBuff); ++i)
    checksum ^= g_txBuff[i];

  // Добавляем контрольную сумму в буфер передачи
  *p++ = checksum;

  g_txBusy = true;

  HAL_UART_Transmit_IT(&huart2, g_txBuff, static_cast<uint16_t>(p - g_txBuff));
}

// Прерывание UART для завершения передачи
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart == &huart2)
    g_txBusy = false;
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
  // Инициализация моторов и энкодеров
  for (uint8_t i = 0; i < 4; ++i) {
    if (g_motors[i].init() != HAL_OK)
      Error_Handler();
    g_encoders[i].init();
  }

  // Запускаем таймер для работы ШИМ
  HAL_TIM_Base_Start_IT(&htim1);
  // Запускаем таймер для обработки данных с энкодера
  HAL_TIM_Base_Start_IT(&htim10);
  // Начинаем принимать данные по UART в прерывании
  HAL_UART_Receive_IT(&huart2, (uint8_t *)&g_rxByte, 1);

  startSpiExchange();

  // Запускаем АЦП для измерения напряжения батареи
  //	HAL_ADC_Start(&hadc1);

  if (g_servo.init(SERVO_INITIAL_PULSE_TICKS) != HAL_OK)
    Error_Handler();

  // Инициализируем тик последнего валидного кадра, чтобы избежать ложного
  // срабатывания таймаута
  g_lastValidFrameTick = HAL_GetTick();

  // Тик последнего обновления управления
  uint32_t lastControlTick{HAL_GetTick()};

  while (1) {

    g_servo.setAngle(g_spiTestBytes[0]);
    if (g_spiRxError)
      Error_Handler();

    bool updateRequired{
        false}; // Флаг, указывающий, что требуется обновление управления
    bool updateTelemetry{
        false}; // Флаг для обновления данных телеметрии в esp32

    // Короткая критическая секция для обмена данными с прерываниями
    __disable_irq();
    // Если пришел новый кадр, применяем команду движения до обновления
    // управления
    if (g_frameReady) {
      if (g_autoControlEnabled != g_pendingAutoControlEnabled) {
        for (uint8_t i = 0; i < 4; ++i)
          g_pidControllers[i].reset();
      }
      g_autoControlEnabled = g_pendingAutoControlEnabled;
      g_motion.vx = g_pendingMotion.vx;
      g_motion.vy = g_pendingMotion.vy;
      g_motion.vz = g_pendingMotion.vz;
      g_frameReady = false;
    }

    // Если пришло прерывание от таймера ПИД регулятора, устанавливаем флаг
    // обновления управления (TIM10)
    if (g_controlUpdate) {
      g_controlUpdate = false;
      updateRequired = true;
    }

    if (g_telemetryUpdate) {
      g_telemetryUpdate = false;
      updateTelemetry = true;
    }

    __enable_irq();

    if (updateTelemetry)
      sendTelemetryFrame();

    //		if (updateTelemetry) {
    //			g_temperatureSensorReady =
    //				g_temperatureSensor.readObjectTemperature(
    //					g_objectTemperatureCelsius) == HAL_OK;
    //			g_testSensor.readTest(g_testValue);
    //		}

    // Если пришло прерывание от таймера ПИД регулятора, обновляем управление
    // моторами
    if (updateRequired) {
      uint32_t now{HAL_GetTick()};
      g_controlDt =
          float((now - lastControlTick) > 0U ? now - lastControlTick : 10U) /
          1000.0f;
      lastControlTick = now;

      // Применяем команду движения к моторам с учетом ПИД регулятора
      applyMotion();
    }

    // Если прошло больше 300 мс с момента последнего валидного кадра,
    // останавливаем все моторы, обнуляем команды движения и сбрасываем ПИД
    // регуляторы, чтобы избежать накопления интегральной ошибки
    if (HAL_GetTick() - g_lastValidFrameTick > g_COMMUNICATION_TIMEOUT_MS) {
      g_motion.vx = 0;
      g_motion.vy = 0;
      g_motion.vz = 0;
      g_pendingMotion.vx = 0;
      g_pendingMotion.vy = 0;
      g_pendingMotion.vz = 0;
      g_frameReady = false;
      //			}
    }

    // Если пришел флаг сброса ПИД регулятора и уставка ноль, а обратная связь
    // тоже ноль, сбрасываем ПИД регуляторы
    if (g_resetPid && g_motion.vx == 0 && g_motion.vy == 0 &&
        g_motion.vz == 0 && g_encoders[MOTOR_LF].readDelta() == 0 &&
        g_encoders[MOTOR_RF].readDelta() == 0 &&
        g_encoders[MOTOR_LB].readDelta() == 0 &&
        g_encoders[MOTOR_RB].readDelta() == 0) {
      g_resetPid = false;
      for (uint8_t i = 0; i < 4; ++i) {
        // Сбрасываем ПИД регулятор, чтобы избежать накопления интегральной
        // ошибки
        g_pidControllers[i].reset();
      }
    }
  }
}
