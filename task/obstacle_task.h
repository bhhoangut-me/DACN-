#pragma once

#include <stdint.h>
#include <stdbool.h>

extern volatile uint16_t currentDistMm;     // 9999=OOR, 0=Ngoài vùng quét
extern volatile int      obsHitCount;
extern volatile bool     selectLeftBranch;  // false=PHẢI (mặc định), true=TRÁI

void obstacle_task_init(void);
void obstacle_task_reset(void);
