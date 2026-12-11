#pragma once

extern int   lineAdc[8];
extern float normSensor[8];

void tctr5000_init(void);
void tctr5000_read_all(void);
void tctr5000_analyze(int *out_max_raw_adc, int *out_high_count, int *out_center4_high_count);
