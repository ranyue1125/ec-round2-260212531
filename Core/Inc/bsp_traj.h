#ifndef __BSP_TRAJ_H
#define __BSP_TRAJ_H
#include "main.h"
#include <stdint.h>
void Traj_Start_Move(float t1,float t2,float t3,float t4);
void Traj_Update(void);
void Set_Target_Angle(uint8_t axis_id,float angle);
void Set_All_Targets(float t1,float t2,float t3,float t4);
void Traj_Update(void);
void Traj_Init(void);
extern float current_angle[4];
extern float target_angle[4];
extern uint8_t limit_flag;
#endif