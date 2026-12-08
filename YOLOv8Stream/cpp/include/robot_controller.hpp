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

  // Обрабатывает отсутствие кадра через watchdog отсутствия объекта.
  void handleMissingFrame();

private:
  ControlCommand command{};        // Последняя рассчитанная команда.
  Timer servoTimer;                // Таймер для расчёта шага движения серво.
  Timer missingObjectTimer;        // Время с момента последнего обнаружения.
  float commandedServoAngle{0.0f}; // Текущий заданный угол серво.
  const float targetPixel;         // Центр кадра в пикселях.
  const float minPlatformSpeed{5.0f};
  const float maxPlatformSpeed{30.0f};
  bool autoControlEnabled{false};  // Режим Auto, сообщённый STM32.
  bool targetAligned{false};
  bool missingObjectTimeoutHandled{false};

  // Рассчитывает угол серво по ошибке Y и обновляет команду.
  void updateServo(float errorY);

  // Продольная скорость по углу серво.
  float calculateVySpeed() const;

  // Боковая скорость для коррекции положения объекта по X.
  float calculateVxSpeed(float errorX) const;

  // Скорость поворота для первичного выравнивания объекта по X.
  float calculateVzSpeed(float errorX) const;

  // Рассчитывает общую величину коррекции платформы по ошибке X.
  float calculateXCorrectionSpeed(float errorX) const;

  // Интерполирует скорость от минимальной до максимальной по величине ошибки.
  float calculatePlatformSpeed(float error, float availableError) const;

  void updateMotors(float errorX);

  // Ограничивает скорость серво и формирует команду движения.
  void moveServo(float angularVelocity);

  // Ограничивает скорости платформы и сохраняет их в команде.
  void returnServoToBase();

  // Останавливает платформу, ищет потерянную цель поворотом и возвращает серво.
  void handleMissingObject();

  // Ограничивает скорости платформы и сохраняет их в команде.
  void setPlatformSpeeds(float forwardSpeed, float lateralSpeed,
                         float rotationSpeed);
};

#endif // ROBOT_CONTROLLER_HPP
