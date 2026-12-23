/**
 * @file motor.hpp
 * @brief Объявляет класс управления DC-мотором, направлением и заполнением ШИМ.
 */
/*
 * motor.hpp
 *
 *  Created on: Aug 5, 2026
 *      Author: Саша
 */

#ifndef INC_MOTOR_HPP_
#define INC_MOTOR_HPP_

#include "pwm_output.hpp"

enum class MotorDirection {
	FORWARD, BACKWARD, STOP
};

class DC_Motor {
public:
	// Конструктор принимает аппаратные ресурсы
	DC_Motor(TIM_HandleTypeDef *htim, uint32_t channel, GPIO_TypeDef *dirPort1,
			uint16_t dirPin1, GPIO_TypeDef *dirPort2, uint16_t dirPin2);

	// Инициализация (запуск ШИМ)
	HAL_StatusTypeDef init();

	// Установка коэффициента заполнения ШИМ от 0 до 100%.
	void setDutyCyclePercent(uint8_t dutyCyclePercent);

	// Управление направлением
	void setDirection(MotorDirection dir);

	// Быстрый останов
	void stop();

private:
	PwmOutput m_pwm; // Объект для управления ШИМ

	GPIO_TypeDef *m_dirPort1;
	uint16_t m_dirPin1;

	GPIO_TypeDef *m_dirPort2;
	uint16_t m_dirPin2;

};

#endif /* INC_MOTOR_HPP_ */
