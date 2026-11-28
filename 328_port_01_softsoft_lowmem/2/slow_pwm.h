#ifndef SLOW_PWM_H
#define SLOW_PWM_H

#include <Arduino.h>

// Initializes polling-based software PWM. Keep the loop calling
// slow_pwm_update() frequently; this is not interrupt-driven PWM.
void slow_pwm_init(int frequency);

// Sets the duty cycle for a pin already registered or registers it in a free
// slot. Values are 0..255. Calls for additional pins beyond the slot limit are
// ignored; MAX channels are defined in slow_pwm.cpp.
void slow_pwm_write(uint8_t pin, uint8_t value);

// Updates every registered output to the state corresponding to the current
// PWM phase. Safe across micros() rollover.
void slow_pwm_update();

#endif // SLOW_PWM_H
