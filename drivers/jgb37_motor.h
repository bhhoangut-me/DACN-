#pragma once

extern int currentPwm;

void jgb37_motor_init(void);
void jgb37_motor_set_pwm(int pwm);
void jgb37_motor_brake_hard(void);
