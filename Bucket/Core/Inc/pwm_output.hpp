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

	// Установка коэффициента заполнения ШИМ в процентах от 0 до 100.
	void setComparePercents(uint8_t dutyCyclePercent) {
		if (dutyCyclePercent > 100)
			dutyCyclePercent = 100;

		const uint32_t compareTicks{static_cast<uint32_t>(
				static_cast<uint64_t>(periodTicks()) * dutyCyclePercent / 100U)};
		setCompareTicks(compareTicks);
	}

	// Установка значения сравнения таймера напрямую в тиках.
	void setCompareTicks(uint32_t ticks) {
		__HAL_TIM_SET_COMPARE(m_htim, m_channel, ticks);
	}

private:
	// Период таймера в тиках: значение автоперезагрузки + 1.
	uint32_t periodTicks() const {
		return __HAL_TIM_GET_AUTORELOAD(m_htim) + 1;
	}

	TIM_HandleTypeDef *m_htim;
	uint32_t m_channel;
};

#endif /* INC_PWM_OUTPUT_HPP_ */
