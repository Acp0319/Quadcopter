#ifndef TASK_H
#define TASK_H

#include "Cfg.h"

void BlueToothTask(void *p_arg);
void GY87Task(void *p_arg);
void ReceiverTask(void *p_arg);
void PIDTask(void *p_arg);
#if UsePIDDebugMode==1
void PIDDebugTask(void *p_arg);
#endif

#endif
