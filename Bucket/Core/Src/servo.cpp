#include "servo.hpp"

Servo::Servo(TIM_HandleTypeDef *htim, uint32_t channel,
		uint32_t maxPulseTicks, uint32_t minPulseTicks) :
		m_pwm{htim, channel}, m_maxPulseTicks{maxPulseTicks}, m_minPulseTicks{
				minPulseTicks} {
}

// Инициализирует сервопривод, устанавливая начальный угол в градусах.
HAL_StatusTypeDef Servo::init(uint32_t initialPulseTicks) {
	const HAL_StatusTypeDef status{m_pwm.start()};
	if (status != HAL_OK)
		return status;

	setCompareTicks(initialPulseTicks);
	return HAL_OK;
}

// Устанавливает угол сервопривода в градусах (0-180).
void Servo::setAngle(uint8_t degrees) {
	if (degrees > 180)
		degrees = 180;

	const uint32_t pulseTicks{m_maxPulseTicks - 
		(m_maxPulseTicks - m_minPulseTicks) * degrees / 180U};
		
	setCompareTicks(pulseTicks);
}

// Устанавливает длительность импульса в тиках таймера для управления сервоприводом.
void Servo::setCompareTicks(uint32_t pulseTicks) {
	if (pulseTicks < m_minPulseTicks)
		pulseTicks = m_minPulseTicks;
	if (pulseTicks > m_maxPulseTicks)
		pulseTicks = m_maxPulseTicks;

	m_pwm.setCompareTicks(pulseTicks);
}
