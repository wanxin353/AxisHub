#pragma once
#include <stdbool.h>
#include <stdint.h>
typedef struct { float motor; uint8_t status,ready; } Feedback;
void Arm_Init(void);
void Arm_Run(void);
unsigned View_TakeFrameCount(void);
void View_Init(void);
void View_Draw(const float angles[6],int selected,int width,int height,float yaw,float pitch);
void Drive_Init(void);
bool Drive_Read(int axis,Feedback *feedback);
bool Drive_Enable(int axis);
bool Drive_Move(int axis,float motor,float ratio,int scale);
void Drive_StopAll(void);
