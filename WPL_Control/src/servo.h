#ifndef SERVO_H_
#define SERVO_H_

#include <stdint.h>

/**
 * @brief Инициализация PWM-канала сервы и установка в центр.
 * @return 0 при успехе, -ENODEV если PWM не готов.
 */
int servo_init(void);

/**
 * @brief Повернуть серву.
 * @param steer Значение от -100 (влево) до +100 (вправо), 0 = центр.
 */
void servo_set(int8_t steer);

/**
 * @brief Получить текущий угол в процентах (-100..+100), потокобезопасно.
 */
int8_t servo_get_steer(void);

/**
 * @brief Получить текущую длительность импульса в микросекундах, потокобезопасно.
 */
uint32_t servo_get_pulse_usec(void);

#endif /* SERVO_H_ */