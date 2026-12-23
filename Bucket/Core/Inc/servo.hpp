/**
 * @file servo.hpp
 * @brief Объявляет управление углом сервопривода через PWM-сигнал.
 */
#ifndef INC_SERVO_HPP_
#define INC_SERVO_HPP_

#include "pwm_output.hpp"

class Servo {
public:
	Servo(TIM_HandleTypeDef *htim, uint32_t channel, uint32_t maxPulseTicks,
			uint32_t minPulseTicks);

	// Инициализирует сервопривод, устанавливая начальный угол в градусах.
	HAL_StatusTypeDef init(uint32_t initialPulseTicks);

	// Устанавливает угол сервопривода в градусах (0-180).
	void setAngle(uint8_t degrees);

	// Устанавливает длительность импульса в тиках таймера для управления сервоприводом.
	void setCompareTicks(uint32_t pulseTicks);

private:
	PwmOutput m_pwm;
	uint32_t m_maxPulseTicks;
	uint32_t m_minPulseTicks;
};

#endif /* INC_SERVO_HPP_ */
