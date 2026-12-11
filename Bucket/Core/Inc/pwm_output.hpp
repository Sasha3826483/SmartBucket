/**
 * @file pwm_output.hpp
 * @brief Объявляет обёртку для запуска и настройки PWM-канала таймера STM32.
 */
#ifndef INC_PWM_OUTPUT_HPP_
#define INC_PWM_OUTPUT_HPP_

#include "stm32f4xx_hal.h"

class PwmOutput {
public:
	// Конструктор принимает указатель на структуру таймера и номер канала таймера
	PwmOutput(TIM_HandleTypeDef *htim, uint32_t channel) :
			m_htim{htim}, m_channel{channel} {
	}

	// Запуск ШИМ на указанном канале таймера
	HAL_StatusTypeDef start() {
		return HAL_TIM_PWM_Start(m_htim, m_channel);
	}

	// Получение периода таймера в тиках (значение автоперезагрузки + 1)
	// Используется для вычисления коэффициента заполнения ШИМ в процентах
	uint32_t periodTicks() const {
		return __HAL_TIM_GET_AUTORELOAD(m_htim) + 1; // Возвращаем период таймера в тиках (регистр ARR + 1)
	}

	// Установка значения сравнения таймера в тиках, что определяет коэффициент заполнения ШИМ
	void setCompare(uint32_t ticks) {
		__HAL_TIM_SET_COMPARE(m_htim, m_channel, ticks);
	}

private:
	TIM_HandleTypeDef *m_htim;
	uint32_t m_channel;
};

#endif /* INC_PWM_OUTPUT_HPP_ */
