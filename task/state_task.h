#pragma once

#include <stdint.h>
#include <stdbool.h>

extern volatile bool     isRunning;
extern volatile uint32_t runStartMs;
extern volatile bool     isManualMode;
extern volatile int      manualPwmCmd;
extern volatile float    manualServoDeg;

void  state_task_init(void);
void  state_task_stop_robot(bool instant_precision_brake);
void  state_task_toggle_robot(void);
void  state_task_set_manual_mode(bool enable_manual);
void  state_task_manual_control(int pwm, float servo_deg, bool hard_brake);
void  state_task_manual_reset_encoder(void);
float state_task_get_elapsed_sec(void);
