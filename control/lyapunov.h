#pragma once

#include <stdbool.h>

extern int   trackStage;        // 1: Thẳng đầu | 2: R500 | 3: Ngã 3 & R800 | 4: Thẳng cuối | 5: Rà đích
extern bool  inR500Curve;
extern long  r500EncOffset;     // Bù xung đồng bộ 2 điểm (Cửa R500 + Ngã 3)
extern bool  forkMaskActive;
extern bool  forkAlreadyPassed;
extern float forkDetectedAtMm;

extern float lyapunovCorrDeg;
extern float e2_mm;
extern float e3_rad;

void lyapunov_init(void);
void lyapunov_reset_run(void);
void lyapunov_zero_center(void);
void lyapunov_update_controller(float dt, long enc_pulses, bool is_running,
                                bool steer_left_at_fork,
                                bool *out_should_stop,
                                bool *out_instant_precision_brake);
