#pragma once

extern float cmdSpeedMS;
extern float motorRpmRef;

void pid_reset(void);
void pid_reset_for_start(void);
void pid_update_motor_speed(float dt, long enc_pulses, float abs_e2);
