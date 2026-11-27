#ifndef ROBOT_CONTROLLER_HPP
#define ROBOT_CONTROLLER_HPP

#include "timer.hpp"

#include <stdint.h>

// Команда управления серво и осями платформы для передачи по SPI.
struct ControlCommand {
  uint8_t angle{0}; // Угол серво в градусах.
  int8_t vx{0};     // Боковое движение.
  int8_t vy{0};     // Продольное движение.
  int8_t vz{0};     // Поворот платформы.
};

// Центр обнаруженного объекта в координатах кадра.
struct DetectionTarget {
  bool found{false};
  float x{0.0f};
  float y{0.0f};
};

// Рассчитывает команды серво и платформы по положению обнаруженного объекта.
class RobotController {
public:
  // frameCenterPixel задаёт центр кадра, относительно которого считаются ошибки
  explicit RobotController(float frameCenterPixel);

  // Устанавливает начальное положение серво и запускает его таймер.
  void initializeServo();

  // Обновляет режим управления, полученный от STM32.
  void updateAutoControlMode(bool enabled);

  // Возвращает текущую команду для отправки на STM32.
  const ControlCommand &getCommand() const;

  // Рассчитывает команды по детекции в Auto, иначе останавливает платформу.
  void updateFromDetection(const DetectionTarget &target);

  // Останавливает платформу и возвращает серво к базовому углу.
  void handleMissingFrame();

private:
  ControlCommand command{}; // Последняя рассчитанная команда.
  Timer servoTimer;         // Таймер для расчёта шага движения серво.
  float commandedServoAngle{0.0f}; // Текущий заданный угол серво.
  const float targetPixel;         // Центр кадра в пикселях.
  bool autoControlEnabled{false};  // Режим Auto, сообщённый STM32.

  // Рассчитывает угол серво по ошибке Y и обновляет команду.
  void updateServo(float errorY);

  // Вычисляет целевую продольную скорость по отклонению серво от целевого угла.
  float calculateTargetForwardSpeed() const;

  // Рассчитывает продольную, боковую и вращательную команды по ошибке X.
  void updatePlatformMotion(float errorX);

  // Вычисляет величину боковой и вращательной коррекции по ошибке X.
  float calculatePlatformCorrectionSpeed(float errorOutsideDeadBand) const;

  // Продольное движение разрешено при центрировании X или продолжается,
  // если оно уже началось до боковой коррекции.
  float calculateVySpeed(float errorOutsideDeadBand) const;

  // Рассчитывает боковую скорость: направление противоположно знаку ошибки X.
  float calculateVxSpeed(float errorX, float correctionSpeed) const;
  float calculateVzSpeed(float errorX, float correctionSpeed) const;

  // Ограничивает скорость серво и формирует команду движения.
  void moveServo(float angularVelocity);

  // Ограничивает скорости платформы и сохраняет их в команде.
  void returnServoToBase();

  // Ограничивает скорости платформы и сохраняет их в команде.
  void setPlatformSpeeds(float forwardSpeed, float lateralSpeed,
                         float rotationSpeed);
};

#endif // ROBOT_CONTROLLER_HPP
