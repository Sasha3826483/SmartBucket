#include "robot_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdio.h>

namespace {

  // Допустимое смещение центра объекта в кадре до начала коррекции.
  constexpr float deadBandPixels{20.0f};

  // Максимальная скорость серво и пропорциональный коэффициент по ошибке Y.
  constexpr float maxServoSpeedDegreesPerSecond{30.0f};
  constexpr float servoSpeedGain{0.2f};

  // Максимальная скорость пkлатформы и коэффициент коррекции по ошибке X.
  constexpr int8_t maxPlatformSpeed{20};
  constexpr float platformSpeedGain{0.2f};

  // Целевой угол серво и диапазон допуска, в котором продольная скорость нулевая.
  constexpr float platformServoStopAngleDegrees{75.0f};
  constexpr float platformServoAngleToleranceDegrees{5.0f};

  // Рабочий диапазон серво и угол, к которому оно возвращается при потере кадра.
  constexpr float minServoTravelAngleDegrees{0.0f};
  constexpr float maxServoTravelAngleDegrees{90.0f};
  constexpr int angleBase{45};

} // namespace

RobotController::RobotController(float frameCenterPixel) : targetPixel(frameCenterPixel) {}

// Задаёт исходный угол в команде и запускает отсчёт времени для серво.
void RobotController::initializeServo() {
  commandedServoAngle = static_cast<float>(angleBase);
  servoTimer.start();
  command.angle = static_cast<uint8_t>(commandedServoAngle);
}

// Сохраняет актуальный режим; сообщение выводится только при его смене.
void RobotController::updateAutoControlMode(bool enabled) {
  if (enabled != autoControlEnabled) {
    printf("STM32 control mode: %s\n", enabled ? "AUTO" : "MANUAL");
  }
  autoControlEnabled = enabled;
}

// Возвращает команду без копирования и запрещает вызывающему коду менять её.
const ControlCommand &RobotController::getCommand() const { return command; }

// (Публичный метод) Обновляет команды только при Auto и наличии цели.
void RobotController::updateFromDetection(const DetectionTarget &target) {
  if (!autoControlEnabled || !target.found) {
    // Сбрасываем временной шаг, чтобы после паузы серво не сделало большой скачок.
    servoTimer.start();
    // Если управления нет, платформа должна остановиться; угол серво сохраняется.
    setPlatformSpeeds(0.0f, 0.0f, 0.0f);
    return;
  }

  // Ошибка — разность между центром кадра и центром обнаруженного объекта.
  updateServo(targetPixel - target.y);
  updatePlatformMotion(targetPixel - target.x);
}

//----------------------------------------------------------------------------------------------//
// Двигаем серво

// Преобразует ошибку положения по вертикали в угловую скорость серво.
void RobotController::updateServo(float errorY) {
  // В мёртвой зоне серво стоит; далее скорость растёт с ошибкой до предела.
  const float errorOutsideDeadBand = std::abs(errorY) - deadBandPixels;
  if (errorOutsideDeadBand > 0.0f) {
    const float speed =
        std::min(maxServoSpeedDegreesPerSecond,
                 errorOutsideDeadBand * servoSpeedGain);
    moveServo(errorY > 0.0f ? speed : -speed);
  } else {
    moveServo(0.0f);
  }
}

// Интегрирует заданную угловую скорость за прошедший интервал времени.
void RobotController::moveServo(float angularVelocity) {
  const float dt = servoTimer.restart();
  angularVelocity =
      std::max(-maxServoSpeedDegreesPerSecond,
               std::min(angularVelocity, maxServoSpeedDegreesPerSecond));
  commandedServoAngle += angularVelocity * dt;
  // Не допускаем выхода серво за механический диапазон.
  commandedServoAngle =
      std::max(minServoTravelAngleDegrees,
               std::min(commandedServoAngle, maxServoTravelAngleDegrees));
  command.angle = static_cast<uint8_t>(commandedServoAngle);
}

//----------------------------------------------------------------------------------------------//
// Шевелим моторы

// Рассчитывает продольную, боковую и вращательную команды по ошибке X.
void RobotController::updatePlatformMotion(float errorX) {
  // Если ошибка X в пределах мёртвой зоны, то боковая и вращательная скорости равны нулю.
  const float errorOutsideDeadBand = std::abs(errorX) - deadBandPixels;

  // Вычисляем общую величину коррекции по ошибке X, которая будет использоваться для боковой и вращательной скорости.
  const float correctionSpeed =
      calculatePlatformCorrectionSpeed(errorOutsideDeadBand);

  // Продольная скорость определяется отдельно, так как она зависит от положения серво и может быть нулевой 
  // даже при наличии ошибки X.
  const float forwardSpeed = calculateVySpeed(errorOutsideDeadBand);

  // Боковая и вращательная скорости направлены противоположно знаку ошибки X.
  const float lateralSpeed = calculateVxSpeed(errorX, correctionSpeed);
  const float rotationSpeed = calculateVzSpeed(errorX, correctionSpeed);

  // Ограничиваем скорости и сохраняем их в команде для STM32.
  setPlatformSpeeds(forwardSpeed, lateralSpeed, rotationSpeed);
}

// Возвращает общую величину боковой и вращательной коррекции по ошибке X.
float RobotController::calculatePlatformCorrectionSpeed(
    float errorOutsideDeadBand) const {
  if (errorOutsideDeadBand <= 0.0f) {
    return 0.0f;
  }

  return std::min(static_cast<float>(maxPlatformSpeed),
                  errorOutsideDeadBand * platformSpeedGain);
}

// Продольное движение разрешено при центрировании X или продолжается,
// если оно уже началось до боковой коррекции.
float RobotController::calculateVySpeed(float errorOutsideDeadBand) const {
  const float targetForwardSpeed = calculateTargetForwardSpeed();
  if (errorOutsideDeadBand <= 0.0f ||
      (command.vy != 0 && targetForwardSpeed != 0.0f)) {
    return targetForwardSpeed;
  }

  return 0.0f;
}

// Вычисляет целевую продольную скорость по отклонению серво от целевого угла.
float RobotController::calculateTargetForwardSpeed() const {

  // Вычисляем ошибку угла серво относительно целевого угла, при котором платформа должна 
  // останавливаться.
  const float servoAngleError =
      platformServoStopAngleDegrees - commandedServoAngle;

  // Вычисляем величину ошибки, которая превышает допустимый диапазон
  const float angleErrorOutsideTolerance =
      std::abs(servoAngleError) - platformServoAngleToleranceDegrees;

  // В пределах допуска продольное движение не требуется.
  if (angleErrorOutsideTolerance <= 0.0f) {
    return 0.0f;
  }

  const float maxSpeed = static_cast<float>(maxPlatformSpeed);

  // Если серво ниже целевого угла, скорость вперёд растёт до максимальной при достижении нижнего предела.
  if (servoAngleError > 0.0f) {
    const float availableAngleError =
        platformServoStopAngleDegrees - platformServoAngleToleranceDegrees -
        minServoTravelAngleDegrees;
    return std::min(maxSpeed,
                    maxSpeed * angleErrorOutsideTolerance / availableAngleError);
  }

  // Выше верхней границы допуска скорость назад растёт до max-угла.
  const float availableAngleError =
      maxServoTravelAngleDegrees - platformServoStopAngleDegrees -
      platformServoAngleToleranceDegrees;
  return -std::min(maxSpeed,
                   maxSpeed * angleErrorOutsideTolerance / availableAngleError);
}

// Рассчитывает боковую скорость: направление противоположно знаку ошибки X.
float RobotController::calculateVxSpeed(float errorX,
                                       float correctionSpeed) const {
  return errorX > 0.0f ? -correctionSpeed : correctionSpeed;
}

// Рассчитывает скорость поворота по знаку ошибки X.
float RobotController::calculateVzSpeed(float errorX,
                                        float correctionSpeed) const {
  return errorX > 0.0f ? correctionSpeed : -correctionSpeed;
}

// Ограничивает скорости и кодирует их в полях команды для STM32.
void RobotController::setPlatformSpeeds(float forwardSpeed, float lateralSpeed,
                                        float rotationSpeed) {
  const float maxSpeed = static_cast<float>(maxPlatformSpeed);

  // Ограничиваем команды платформы и округляем их до целочисленного формата SPI.
  forwardSpeed = std::max(-maxSpeed, std::min(forwardSpeed, maxSpeed));
  lateralSpeed = std::max(-maxSpeed, std::min(lateralSpeed, maxSpeed));
  rotationSpeed = std::max(-maxSpeed, std::min(rotationSpeed, maxSpeed));

  // Сохраняем ограниченные и округлённые значения в команде для передачи по SPI.
  command.vy = static_cast<int8_t>(std::lround(forwardSpeed));
  command.vx = static_cast<int8_t>(std::lround(lateralSpeed));
  command.vz = static_cast<int8_t>(std::lround(rotationSpeed));
}

//----------------------------------------------------------------------------------------------//

// Обрабатывает пустой кадр: задаёт базовый угол серво и останавливает платформу.
void RobotController::handleMissingFrame() {
  returnServoToBase();
  setPlatformSpeeds(0.0f, 0.0f, 0.0f);
}

// Немедленно задаёт базовый угол при потере кадра.
void RobotController::returnServoToBase() {
  commandedServoAngle = static_cast<float>(angleBase);
  command.angle = static_cast<uint8_t>(commandedServoAngle);
  servoTimer.start();
}
