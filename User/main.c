#include "stm32f4xx.h"                  // Device header
#include "ucos_ii.h"
#include "Init.h"
#include "Tool.h"
#include "Task.h"
#include "Cfg.h"
#include <os_trace.h>

/*******************************************
 *										   *
 *      参考系为磁NED系，机体系为FRD系     *
 *										   *
 *******************************************
 */
 
/****************************************************
 *┌────────────────────────────────────────────────┐*
 *|												   |*
 *|	(桨叶逆时针旋转)		(桨叶顺时针旋转)	   |*
 *|	  电机1:PA9					电机2:PA11		   |*
 *|			*						*			   |*
 *|			  *					  *				   |*
 *|				*				*				   |*
 *|				  *			  *					   |*
 *|					*********					   |*
 *|					*	∧	*					   |*
 *|					*	|	*					   |*
 *|					*	|	*					   |*
 *|					*********					   |*
 *|				  *			  *					   |*
 *|				*				*				   |*
 *|			  *					  *				   |*
 *|			*						*			   |*
 *|	  电机3:PA8					电机4:PA10		   |*
 *|	(桨叶顺时针旋转)		(桨叶逆时针旋转)	   |*
 *|												   |*
 *└────────────────────────────────────────────────┘*
 ****************************************************
 */
 
 /***********************************************
  *												*
  *通道1:	副翼(Roll)		遥控器右操纵杆横向;	*
  *通道2:	升降(Pitch)		遥控器右操纵杆纵向;	*
  *通道3:	油门(Throttle)	遥控器左操纵杆纵向;	*
  *通道4:	方向(dYaw)		遥控器左操纵杆横向;	*
  *通道5~8:	辅助通道						  .	*
  *												*
  ***********************************************
  */

//任务栈定义
OS_STK StartStk[StartStkSize];
OS_STK BlueToothStk[BlueToothStkSize];
OS_STK GY87Stk[GY87StkSize];
OS_STK ReceiverStk[ReceiverStkSize];
OS_STK PIDStk[PIDStkSize];
#if UsePIDDebugMode==1
OS_STK PIDDebugStk[PIDDebugStkSize];
#endif

//信号量定义
OS_EVENT *Sem_GY87;				//TIM3每10ms通知GY87任务采集
OS_EVENT *Sem_BlueTooth;		//GY87数据就绪后，通知蓝牙任务发送数据，蓝牙发送频率为10Hz，即采集10次数据后才发送一次
OS_EVENT *Sem_Receiver;			//每次PPM信号到来时通知ReceiverTask处理帧信号
OS_EVENT *Sem_Attitude_Ready;	//一次姿态解算完成时，通知PIDTask()运行

#if UsePIDDebugMode==1
OS_EVENT *Sem_PIDDebug;       //只唤醒低优先级调试发送任务
#endif

extern void  OS_CPU_SysTickInitFreq (INT32U  cpu_freq);

void StartTask(void *p_arg);

int main()
{
	INT8U err;
	BSP();
	OSInit();
	OSTaskCreate(StartTask,(void *)0,(OS_STK *)&StartStk[StartStkSize-1],StartPrio);
	OSTaskNameSet(StartPrio,(INT8U *)"StartTask",&err);
	OSStart();
	while(1)
	{
		;
	}
}

void StartTask(void *p_arg)
{
	(void)p_arg;
	INT8U err;
	
	OS_CPU_SysTickInitFreq(84000000);
	OS_TRACE_INIT();
	
	Sem_GY87=OSSemCreate(0);
	Sem_BlueTooth=OSSemCreate(0);
	Sem_Receiver=OSSemCreate(0);
	Sem_Attitude_Ready=OSSemCreate(0);
#if UsePIDDebugMode==1
	Sem_PIDDebug=OSSemCreate(0);
#endif
	
	OSTaskCreate(BlueToothTask,(void *)0,(OS_STK *)&BlueToothStk[BlueToothStkSize-1],BlueToothPrio);
	OSTaskNameSet(BlueToothPrio,(INT8U *)"BlueToothTask",&err);
	OSTaskCreate(ReceiverTask,(void *)0,(OS_STK *)&ReceiverStk[ReceiverStkSize-1],ReceiverPrio);
	OSTaskNameSet(ReceiverPrio,(INT8U *)"ReceiverTask",&err);
	OSTaskCreate(PIDTask,(void *)0,(OS_STK *)&PIDStk[PIDStkSize-1],PIDPrio);
	OSTaskNameSet(PIDPrio,(INT8U *)"PIDTask",&err);
	
#if UsePIDDebugMode==1
    if(Sem_PIDDebug!=0)
    {
        OSTaskCreate(PIDDebugTask,(void *)0,(OS_STK *)&PIDDebugStk[PIDDebugStkSize-1],PIDDebugPrio);
        OSTaskNameSet(PIDDebugPrio,(INT8U *)"PIDDebugTask",&err);
    }
#endif

	ESCSetThrottle(1000,1000,1000,1000);
	
	if(Sem_GY87!=0&&OSTaskCreate(GY87Task,(void *)0,(OS_STK *)&GY87Stk[GY87StkSize-1],GY87Prio)==OS_ERR_NONE)
	{
		OSTaskNameSet(GY87Prio,(INT8U *)"GY87Task",&err);
		GY87TimerStart();
	}

	OSTaskDel(OS_PRIO_SELF);
}
