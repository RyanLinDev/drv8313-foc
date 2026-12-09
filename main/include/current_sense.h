#pragma once

void current_sense_init(void);

/* 必须在三相关断时调用：采样偏置，作为双向电流的零点 */
void current_sense_calibrate(void);

/* ia / ib 单位 A，vbus 单位 V */
void current_sense_read(float *ia, float *ib, float *vbus);
