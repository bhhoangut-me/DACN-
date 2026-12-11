#pragma once

#include <stdint.h>

extern volatile long encoderPulses;
extern volatile long currentRunPulses;

extern float distanceMm;
extern float motorRpm;
extern float actualSpeedMmS;
extern float actualSpeedMS;

void jgb37_encoder_init(void);
long jgb37_encoder_get_reliable_pulses(void);
void jgb37_encoder_reset_run(void);
long jgb37_encoder_update(float dt);
