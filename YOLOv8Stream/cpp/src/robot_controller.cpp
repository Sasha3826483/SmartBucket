#include "robot_controller.hpp"

#include "time.h"
#include <algorithm>
#include <cmath>
#include <stdio.h>

namespace {

// Допустимое смещение центра объекта в кадре до начала коррекции.
constexpr float g_deadBandPixels{20.0f};

// Максимальная скорость серво и пропорциональный коэффициент по ошибке Y.
constexpr float g_maxServoSpeedDegreesPerSecond{30.0f};
constexpr float g_servoSpeedGain{0.3f};

// Минимальная и максимальная скорость платформы
constexpr float g_minPlatformSpeed{10.0f};
constexpr float g_maxPlatformSpeed{30.0f};

// Целевой угол серво и допуск, в котором продольное движение останавливается.
constexpr float g_platformServoStopAngleDegrees{90.0f};
constexpr float g_platformServoAngleToleranceDegrees{3.0f};

// Рабочий диапазон серво и угол, к которому оно возвращается при потере кадра.
constexpr float g_minServoTravelAngleDegrees{0.0f};
constexpr float g_maxServoTravelAngleDegrees{140.0f};

constexpr int g_angleBase{45};

constexpr float g_missingObjectSearchDelaySeconds{
    5.0f}; // Задержка перед началом поиска цели поворотом
constexpr float g_searchDirectionIntervalSeconds{
    4.0f}; // Интервал между изменениями направления поиска
constexpr float g_missingObjectTimeoutSeconds{
    5.0f}; // Таймаут после которого серво возвращается в базовый угол

} // namespace

RobotController::RobotController(float frameCenterPixel)
    : targetPixel(frameCenterPixel) {}

// Задаёт исходный угол в команде и запускает отсчёт времени для серво.
void RobotController::initializeServo() {
  commandedServoAngle = static_cast<float>(g_angleBase);
  servoTimer.start();
  command.angle = static_cast<uint8_t>(commandedServoAngle);
}

// Сохраняет актуальный режим; сообщение выводится только при его смене.
void RobotController::updateAutoControlMode(bool enabled) {
  if (enabled != autoControlEnabled) {
    printf("STM32 control mode: %s\n", enabled ? "AUTO" : "MANUAL");
    missingObjectTimer.reset();
    missingObjectTimeoutHandled = false;
  }
  autoControlEnabled = enabled;
}

// Возвращает команду без копирования и запрещает вызывающему коду менять её.
const ControlCommand &RobotController::getCommand() const { return command; }

//----------------------------------------------------------------------------------------------//
// (Публичный метод) Обновляет команды только при Auto и наличии цели.
void RobotController::updateFromDetection(const DetectionTarget &target) {
  // Если режим Auto не включён, сбрасываем таймер серво и останавливаем
  // платформу.
  if (!autoControlEnabled) {
    // Сбрасываем временной шаг, чтобы после паузы серво не делало бросок
    servoTimer.start();

    missingObjectTimer.reset(); // Сбрасываем таймер отсутствия объекта, чтобы
                                // не запускать поиск поворотом
    targetAligned = false;      // Сбрасываем флаг выравнивания цели, чтобы при
                           // следующем обнаружении начать выравнивание заново
    missingObjectTimeoutHandled =
        false; // Сбрасываем флаг таймаута отсутствия объекта, чтобы при
               // следующем обнаружении снова выполнять возврат серво к базовому
               // углу
    returnServoToBase(); // Возвращаем серво к базовому углу
    setPlatformSpeeds(0.0f, 0.0f, 0.0f);
    return;
  }

  // При потере цели останавливаем платформу, затем запускаем поиск поворотом.
  if (!target.found) {
    handleMissingObject();
    return;
  }

  // После долгой потери цели при повторном обнаружении выравниваемся заново.
  if (missingObjectTimer.isRunning() &&
      missingObjectTimer.elapsedSeconds() >= g_missingObjectSearchDelaySeconds) {
    targetAligned = false;
  }

  // Если цель найдена, сбрасываем таймер отсутствия объекта и флаг таймаута.
  missingObjectTimer.reset();
  missingObjectTimeoutHandled = false;

  // Вычисляем ошибки по X и Y относительно центра кадра.
  float dx{targetPixel - target.x};
  float dy{targetPixel - target.y};

  updateServo(dy);
  updateMotors(dx);
}

//----------------------------------------------------------------------------------------------//
// Двигаем серво

// Преобразует ошибку положения по вертикали в угловую скорость серво.
void RobotController::updateServo(float errorY) {
  // Если ошибка Y в пределах мёртвой зоны, серво не двигается.
  const float errorOutsideDeadBand = std::abs(errorY) - g_deadBandPixels;
  if (errorOutsideDeadBand > 0.0f) {
    // Вычисляем угловую скорость серво пропорционально ошибке Y
    const float angleVelocity = std::min(g_maxServoSpeedDegreesPerSecond,
                                         errorOutsideDeadBand * g_servoSpeedGain);
    moveServo(errorY > 0.0f ? angleVelocity : -angleVelocity);
  } else {
    moveServo(0.0f);
  }
}

// Интегрирует заданную угловую скорость за прошедший интервал времени.
void RobotController::moveServo(float angularVelocity) {
  const float dt = servoTimer.restart();
  angularVelocity =
      std::max(-g_maxServoSpeedDegreesPerSecond,
               std::min(angularVelocity, g_maxServoSpeedDegreesPerSecond));
  commandedServoAngle += angularVelocity * dt;
  // Не допускаем выхода серво за механический диапазон.
  commandedServoAngle =
      std::max(g_minServoTravelAngleDegrees,
               std::min(commandedServoAngle, g_maxServoTravelAngleDegrees));
  command.angle = static_cast<uint8_t>(commandedServoAngle);
}

//----------------------------------------------------------------------------------------------//
// Шевелим моторы

// Сначала разворачивает платформу к объекту, затем включает движение.
void RobotController::updateMotors(float errorX) {
  if (!targetAligned) {
    if (std::abs(errorX) > g_deadBandPixels) {
      setPlatformSpeeds(0.0f, 0.0f, calculateVzSpeed(errorX));
      return;
    }
    targetAligned = true;
  }

  const float forwardSpeed = calculateVySpeed();
  const float lateralSpeed =
      (forwardSpeed != 0.0f ? calculateVxSpeed(errorX) : 0.0f);
  setPlatformSpeeds(forwardSpeed, lateralSpeed, 0.0f);
}

// Боковое движение в сторону объекта.
float RobotController::calculateVxSpeed(float errorX) const {
  const float speed = calculateXCorrectionSpeed(errorX);
  return errorX > 0.0f ? -speed : speed;
}

// Продольная скорость определяется ошибкой угла серво после выравнивания.
float RobotController::calculateVySpeed() const {

  // Вычисляем ошибку угла серво относительно целевого угла
  const float servoAngleError =
      g_platformServoStopAngleDegrees - commandedServoAngle;

  // Вычисляем величину ошибки, которая превышает допустимый диапазон
  const float angleErrorOutsideTolerance =
      std::abs(servoAngleError) - g_platformServoAngleToleranceDegrees;

  // В пределах допуска продольное движение не требуется.
  if (angleErrorOutsideTolerance <= 0.0f) {
    return 0.0f;
  }

  float availableAngleError{0.0f};

  // Угол меньше целевого: едем вперёд, чтобы увеличить угол серво.
  if (servoAngleError > 0.0f) {
    availableAngleError = g_platformServoStopAngleDegrees -
                          g_platformServoAngleToleranceDegrees -
                          g_minServoTravelAngleDegrees;
  } else {
    // Угол больше целевого: едем назад, чтобы уменьшить угол серво.
    availableAngleError = g_maxServoTravelAngleDegrees -
                          g_platformServoStopAngleDegrees -
                          g_platformServoAngleToleranceDegrees;
  }

  const float speed =
      calculatePlatformSpeed(angleErrorOutsideTolerance, availableAngleError);
  return servoAngleError > 0.0f ? speed : -speed;
}

// Поворот на месте при первичном выравнивании цели по центру кадра.
float RobotController::calculateVzSpeed(float errorX) const {
  const float speed = calculateXCorrectionSpeed(errorX);
  return errorX > 0.0f ? -speed : speed;
}

float RobotController::calculateXCorrectionSpeed(float errorX) const {
  const float errorOutsideDeadBand = std::abs(errorX) - g_deadBandPixels;
  const float availableError = targetPixel - g_deadBandPixels;
  return calculatePlatformSpeed(errorOutsideDeadBand, availableError);
}

// Рассчитывает скорость платформы по ошибке и доступной ошибке.
float RobotController::calculatePlatformSpeed(float error,
                                              float availableError) const {
  if (error <= 0.0f || availableError <= 0.0f) {
    return 0.0f;
  } else {
    const float ratio = std::min(error / availableError, 1.0f);
    return g_minPlatformSpeed + (g_maxPlatformSpeed - g_minPlatformSpeed) * ratio;
  }
}

// Ограничивает скорости и кодирует их в полях команды для STM32.
void RobotController::setPlatformSpeeds(float Vy, float Vx, float Vz) {
  const float maxSpeed = g_maxPlatformSpeed;

  // Ограничиваем команды платформы и округляем их до целочисленного формата
  // SPI.
  float forwardSpeed = std::max(-maxSpeed, std::min(Vy, maxSpeed));
  float lateralSpeed = std::max(-maxSpeed, std::min(Vx, maxSpeed));
  float rotationSpeed = std::max(-maxSpeed, std::min(Vz, maxSpeed));

  // Сохраняем ограниченные и округлённые значения в команде для передачи по
  // SPI.
  command.vy = static_cast<int8_t>(std::lround(forwardSpeed));
  command.vx = static_cast<int8_t>(std::lround(lateralSpeed));
  command.vz = static_cast<int8_t>(std::lround(rotationSpeed));
}

//----------------------------------------------------------------------------------------------//
// Обрабатываем потерю кадра и отсутствие цели

// После потери объекта сначала останавливает платформу, затем ищет цель
// поворотом.
void RobotController::handleMissingObject() {
  servoTimer.start();
  if (!missingObjectTimer.isRunning()) {
    missingObjectTimer.start();
  }
  const float missingSeconds = missingObjectTimer.elapsedSeconds();
  if (!missingObjectTimeoutHandled &&
      missingSeconds >= g_missingObjectTimeoutSeconds) {
    returnServoToBase();
    missingObjectTimeoutHandled = true;
  }

  float rotationSpeed{0.0f};
  if (missingSeconds >= g_missingObjectSearchDelaySeconds) {
    const float searchSeconds =
        missingSeconds - g_missingObjectSearchDelaySeconds;
    const int directionChanges =
        static_cast<int>(searchSeconds / g_searchDirectionIntervalSeconds);
    rotationSpeed =
        directionChanges % 2 == 0 ? g_minPlatformSpeed : -g_minPlatformSpeed;
  }
  setPlatformSpeeds(0.0f, 0.0f, rotationSpeed);
}

// Немедленно задаёт базовый угол при потере кадра.
void RobotController::returnServoToBase() {
  commandedServoAngle = static_cast<float>(g_angleBase);
  command.angle = static_cast<uint8_t>(commandedServoAngle);
  servoTimer.start();
}
