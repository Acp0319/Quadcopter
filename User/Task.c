#include "stm32f4xx.h"                  // Device header
#include "ucos_ii.h"
#include "Tool.h"
#include <math.h>

//共享变量
RawSensorFrame raw_sensorframe;				//从传感器读取到的原始数据
SensorFrame corrected_raw_sensorframe;		//经过校准之后的数据，但还没有转换到FRD坐标系
SensorFrame sensorframe;					//转换到FRD后的数据

Quaternion quaternion;			//四元数
EulerAngles eulerangles;		//欧拉角
float RotationMatrix[3][3];		//旋转矩阵

Target target;			//目标姿态及油门
DataFrame dataframe;	//时间戳、陀螺仪数据、欧拉角数据，供PID任务使用

#if UseTheHostComputerToVerifyAttitudeCalculation==1
static uint8_t host_attitude_ready=0;
#endif

//信号量定义
extern OS_EVENT *Sem_BlueTooth;			//GY87数据就绪后，通知蓝牙任务发送数据
extern OS_EVENT *Sem_GY87;				//TIM3通知GY87Task采集数据
extern OS_EVENT *Sem_Receiver;			//每次PPM信号到来时通知ReceiverTask处理帧信号
extern OS_EVENT *Sem_Attitude_Ready;	//一次姿态解算完成时，通知PIDTask()运行

void BlueToothTask(void *p_arg)
{
	#if OS_CRITICAL_METHOD==3u
	OS_CPU_SR  cpu_sr = 0u;
	#endif
	
	(void)p_arg;
	INT8U err;
	
	RawSensorFrame bluetooth_raw_sensorframe;
	SensorFrame bluetooth_sensorframe;
	Quaternion bluetooth_quaternion;
	EulerAngles bluetooth_eulerangles;
	
#if UseTheHostComputerToVerifyAttitudeCalculation==1
	uint8_t bluetooth_attitude_ready;
#endif
	
	while(1)
	{
		OSSemPend(Sem_BlueTooth,0,&err);
		if(err==OS_ERR_NONE)
		{
			//进入临界区获取读到的数据
			OS_ENTER_CRITICAL();
			bluetooth_raw_sensorframe=raw_sensorframe;
			bluetooth_sensorframe=sensorframe;
			bluetooth_quaternion=quaternion;
			bluetooth_eulerangles=eulerangles;
			
#if UseTheHostComputerToVerifyAttitudeCalculation==1
			bluetooth_attitude_ready=host_attitude_ready;
#endif
			
			OS_EXIT_CRITICAL();
			
			//发送数据
			DataTransfer(bluetooth_raw_sensorframe,bluetooth_sensorframe,bluetooth_quaternion,bluetooth_eulerangles);
			
#if UseTheHostComputerToVerifyAttitudeCalculation==1
			if(bluetooth_attitude_ready)
			{
				HostComputerSendAttitude(bluetooth_eulerangles);
			}
#endif
			
		}
	}
}

void GY87Task(void *p_arg)
{
	(void)p_arg;
	INT8U err;
	
	ErrorType errtype;
	uint8_t firstexec=1;
	uint8_t frames_since_send=0;
	RawSensorFrame gy87_raw_sensorframe={0};
	SensorFrame gy87_corrected_raw_sensorframe;
	SensorFrame gy87_sensorframe={0};
	SensorFrame last_gy87_sensorframe;
	float dt=0.0f;
	uint32_t maxcount=0xFFFFFFFF;	//DWT->CYCCNT的最大值
	Quaternion dq_w;
	Quaternion dq;
	Quaternion s;
	Quaternion Omega;
	Quaternion gy87_quaternion;				//四元数
	EulerAngles gy87_eulerangles;			//欧拉角
	float gy87_RotationMatrix[3][3];		//旋转矩阵
	float normed_accel[3],normed_mag[3],unitvector_up[3]={0.0f,0.0f,-1.0f},unitvector_mag[3],predicted_accel[3],predicted_mag[3],r[6];
	float transposed_q[3][3],J_accel[3][4],J_mag[3][4];
	uint8_t mag_readed=0;
	uint8_t mag_updated=0;
	DataFrame gy87_dataframe;
	
	Omega.w=0.0f;
	
	#if OS_CRITICAL_METHOD==3u
	OS_CPU_SR  cpu_sr = 0u;
	#endif
	
	while(1)
	{
		OSSemPend(Sem_GY87,0,&err);
		if(err!=OS_ERR_NONE) continue;
		//合并积压的定时通知，只采集当前一帧。
		OSSemSet(Sem_GY87,0,&err);
		if(err!=OS_ERR_NONE) continue;

		//MPU与TIM3相位独立；未就绪时跳过，避免重复使用旧角速度积分。
		if(!Read_MPU6050_Frame(&gy87_raw_sensorframe)) continue;
		if(Read_HMC5883L_Values(&gy87_raw_sensorframe.mag[0],&gy87_raw_sensorframe.mag[1],&gy87_raw_sensorframe.mag[2])==0x01)
		{
			mag_readed=1;
			gy87_raw_sensorframe.mag_timestamp=DWT->CYCCNT;
		}
		CalibrationAndUnitConversion(gy87_raw_sensorframe,&gy87_corrected_raw_sensorframe);
		
		last_gy87_sensorframe=gy87_sensorframe;
		
		RawToFRD(&gy87_corrected_raw_sensorframe,&gy87_sensorframe);
		OS_ENTER_CRITICAL();
		raw_sensorframe=gy87_raw_sensorframe;
		corrected_raw_sensorframe=gy87_corrected_raw_sensorframe;
		sensorframe=gy87_sensorframe;
		OS_EXIT_CRITICAL();
		gy87_dataframe.timestamp=gy87_sensorframe.timestamp;
		for(int i=0;i<3;i++)
		{
			gy87_dataframe.gyro[i]=gy87_sensorframe.gyro[i];
		}
		
		if(firstexec)
		{
			if(mag_readed)
			{
				InitializeQuaternion(&gy87_quaternion,gy87_sensorframe);
				MatrixOfQuaternion(&gy87_quaternion,gy87_RotationMatrix);
				Transpose(gy87_RotationMatrix,transposed_q);
				QuaternionToEulerAngles(gy87_RotationMatrix,&gy87_eulerangles);
				gy87_dataframe.roll=gy87_eulerangles.roll;
				gy87_dataframe.pitch=gy87_eulerangles.pitch;
				gy87_dataframe.yaw=gy87_eulerangles.yaw;
				OS_ENTER_CRITICAL();
				quaternion=gy87_quaternion;
				for(int i=0;i<3;i++)
				{
					for(int j=0;j<3;j++)
					{
						RotationMatrix[i][j]=gy87_RotationMatrix[i][j];
					}
				}
				eulerangles=gy87_eulerangles;
#if UseTheHostComputerToVerifyAttitudeCalculation==1
				host_attitude_ready=1;
#endif
				dataframe=gy87_dataframe;
				OS_EXIT_CRITICAL();
				firstexec=0;
			}
		}
		else
		{
			if(last_gy87_sensorframe.mag_timestamp==gy87_sensorframe.mag_timestamp)
			{
				mag_updated=0;
			}
			else
			{
				mag_updated=1;
			}
			if(last_gy87_sensorframe.timestamp>gy87_sensorframe.timestamp)
			{
				dt=((float)(maxcount-last_gy87_sensorframe.timestamp+gy87_sensorframe.timestamp+1))/84000000.0f;
			}
			else
			{
				dt=((float)(gy87_sensorframe.timestamp-last_gy87_sensorframe.timestamp))/84000000.0f;
			}
			Omega.x=gy87_sensorframe.gyro[0];
			Omega.y=gy87_sensorframe.gyro[1];
			Omega.z=gy87_sensorframe.gyro[2];
			QuaternionMul(&gy87_quaternion,&Omega,&dq_w);
			QuaternionMulC(&dq_w,0.5f,&dq_w);
			if(!NormVector(gy87_sensorframe.accel,normed_accel))
			{
				QuaternionMulC(&dq_w,dt,&dq_w);
				gy87_quaternion.w=gy87_quaternion.w+dq_w.w;
				gy87_quaternion.x=gy87_quaternion.x+dq_w.x;
				gy87_quaternion.y=gy87_quaternion.y+dq_w.y;
				gy87_quaternion.z=gy87_quaternion.z+dq_w.z;
				if(!NormQuaternion(&gy87_quaternion,&gy87_quaternion))
				{
					errtype=ERR_NEW_QUATERNION_NORM_EQUAL_0_WHEN_ACCEL_NORM_EQUAL_0;
					ErrorHandle(errtype);
				}
				MatrixOfQuaternion(&gy87_quaternion,gy87_RotationMatrix);
				Transpose(gy87_RotationMatrix,transposed_q);
				QuaternionToEulerAngles(gy87_RotationMatrix,&gy87_eulerangles);
				gy87_dataframe.roll=gy87_eulerangles.roll;
				gy87_dataframe.pitch=gy87_eulerangles.pitch;
				gy87_dataframe.yaw=gy87_eulerangles.yaw;
				
				OS_ENTER_CRITICAL();
				quaternion=gy87_quaternion;
				for(int i=0;i<3;i++)
				{
					for(int j=0;j<3;j++)
					{
						RotationMatrix[i][j]=gy87_RotationMatrix[i][j];
					}
				}
				eulerangles=gy87_eulerangles;
				dataframe=gy87_dataframe;
				OS_EXIT_CRITICAL();
				OSSemPost(Sem_Attitude_Ready);
				continue;
			}
			Cal_3_3_plus_3_1(transposed_q,unitvector_up,predicted_accel);
			for(int i=0;i<3;i++)
			{
				r[i]=predicted_accel[i]-normed_accel[i];
			}
			CalJAccel(&gy87_quaternion,J_accel);
			s.w=0.0f;
			s.x=0.0f;
			s.y=0.0f;
			s.z=0.0f;
			for(int i=0;i<4;i++)
			{
				for(int j=0;j<3;j++)
				{
					if(i==0) s.w+=J_accel[j][i]*r[j];
					if(i==1) s.x+=J_accel[j][i]*r[j];
					if(i==2) s.y+=J_accel[j][i]*r[j];
					if(i==3) s.z+=J_accel[j][i]*r[j];
				}
			}
			if(mag_updated)
			{
				if(NormVector(gy87_sensorframe.mag,normed_mag))
				{
					UpdateUnitvectorMag(gy87_RotationMatrix,normed_mag,unitvector_mag);
					Cal_3_3_plus_3_1(transposed_q,unitvector_mag,predicted_mag);
					for(int i=3;i<6;i++)
					{
						r[i]=predicted_mag[i-3]-normed_mag[i-3];
					}
					CalJMag(&gy87_quaternion,unitvector_mag,J_mag);
					for(int i=0;i<4;i++)
					{
						for(int j=0;j<3;j++)
						{
							if(i==0) s.w+=J_mag[j][i]*r[j+3];
							if(i==1) s.x+=J_mag[j][i]*r[j+3];
							if(i==2) s.y+=J_mag[j][i]*r[j+3];
							if(i==3) s.z+=J_mag[j][i]*r[j+3];
						}
					}
				}
			}
			if(!NormQuaternion(&s,&s))
			{
				s.w=0.0f;
				s.x=0.0f;
				s.y=0.0f;
				s.z=0.0f;
			}
			QuaternionMulC(&s,BETA,&s);
			dq.w=dq_w.w-s.w;
			dq.x=dq_w.x-s.x;
			dq.y=dq_w.y-s.y;
			dq.z=dq_w.z-s.z;
			QuaternionMulC(&dq,dt,&dq);
			dq.w=gy87_quaternion.w+dq.w;
			dq.x=gy87_quaternion.x+dq.x;
			dq.y=gy87_quaternion.y+dq.y;
			dq.z=gy87_quaternion.z+dq.z;
			if(!NormQuaternion(&dq,&gy87_quaternion))
			{
				errtype=ERR_NEW_QUATERNION_NORM_EQUAL_0;
				ErrorHandle(errtype);
			}
			MatrixOfQuaternion(&gy87_quaternion,gy87_RotationMatrix);
			Transpose(gy87_RotationMatrix,transposed_q);
			QuaternionToEulerAngles(gy87_RotationMatrix,&gy87_eulerangles);
			gy87_dataframe.roll=gy87_eulerangles.roll;
			gy87_dataframe.pitch=gy87_eulerangles.pitch;
			gy87_dataframe.yaw=gy87_eulerangles.yaw;
		}
		
		if(!firstexec)
		{
			OS_ENTER_CRITICAL();
			quaternion=gy87_quaternion;
			for(int i=0;i<3;i++)
			{
				for(int j=0;j<3;j++)
				{
					RotationMatrix[i][j]=gy87_RotationMatrix[i][j];
				}
			}
			eulerangles=gy87_eulerangles;
			dataframe=gy87_dataframe;
			OS_EXIT_CRITICAL();
			OSSemPost(Sem_Attitude_Ready);
		}
		
		//每采集10帧通知一次，100Hz采集时蓝牙约10Hz
		if(++frames_since_send==10U)
		{
			frames_since_send=0;
			OSSemPost(Sem_BlueTooth);
		}
	}
}

void ReceiverTask(void *p_arg)
{
	(void)p_arg;
	INT8U err;
	
	#if OS_CRITICAL_METHOD==3u
	OS_CPU_SR  cpu_sr = 0u;
	#endif
	
	RawPPMInfo receivertask_rawppminfo;
	Target receivertask_target;
	static uint32_t LastCapture=0;		//上一次捕获到的计数值
    static uint8_t ChannelIndex=0;		//指示下一个要写入PulseWidth的通道
    uint32_t CurrentCapture;			//本次捕获到的计数值
	float roll,pitch,dyaw,throttle;
	uint8_t data_not_ready=1;
	
	while(1)
	{
		OSSemPend(Sem_Receiver,0,&err);
		if(err==OS_ERR_NONE)
		{
			CurrentCapture=TIM2->CCR1;
			uint32_t PulseWidth;			//本次脉冲的宽度，通过计数值相减获取<--┐
			if(CurrentCapture>LastCapture)								//--┐      |
			{															//  |      |
				PulseWidth=CurrentCapture-LastCapture;					//  |      |
			}															//  |------┘
			else														//  |
			{															//  |
				PulseWidth=(0xFFFF-LastCapture)+CurrentCapture+1;		//  |
			}															//--┘
			//严格的脉冲宽度验证
			if(PulseWidth>2500)
			{
				data_not_ready=0;
				//识别为帧同步脉冲，识别一帧的结束
				if(ChannelIndex>=4)	//至少要有4个通道才认为是有效帧
				{
					roll=((float)(receivertask_rawppminfo.PPMChannels[0]-PPM_CHANNEL_MEAN)/(float)(PPM_CHANNEL_MEAN-PPM_CHANNEL_MIN))*ROLL_MAX;
					pitch=((float)(receivertask_rawppminfo.PPMChannels[1]-PPM_CHANNEL_MEAN)/(float)(PPM_CHANNEL_MEAN-PPM_CHANNEL_MIN))*PITCH_MAX;
					dyaw=((float)(receivertask_rawppminfo.PPMChannels[3]-PPM_CHANNEL_MEAN)/(float)(PPM_CHANNEL_MEAN-PPM_CHANNEL_MIN))*W_YAW_MAX;
					throttle=((float)(receivertask_rawppminfo.PPMChannels[2]-PPM_CHANNEL_MIN)/(float)(PPM_CHANNEL_MAX-PPM_CHANNEL_MIN));
					receivertask_target.target_roll=roll;
					receivertask_target.target_pitch=pitch;
					receivertask_target.d_yaw=dyaw;
					receivertask_target.throttle=throttle;
					receivertask_target.timestamp=receivertask_rawppminfo.timestamp;
					receivertask_target.target_yaw=0.0f;
					OS_ENTER_CRITICAL();
					target=receivertask_target;
					OS_EXIT_CRITICAL();
				}
				ChannelIndex=0;
			} 
			//通道脉冲范围检查
			else if(!data_not_ready&&PulseWidth>=PPM_CHANNEL_MIN-100&&PulseWidth<=PPM_CHANNEL_MAX+100&&ChannelIndex<8)
			{
				if(ChannelIndex==0) receivertask_rawppminfo.timestamp=DWT->CYCCNT;
				receivertask_rawppminfo.PPMChannels[ChannelIndex]=Clip_int(PulseWidth,PPM_CHANNEL_MIN,PPM_CHANNEL_MAX); //将脉冲宽度存入数组
				ChannelIndex++;
			}
			//无效脉冲，重置通道计数（可能是噪声）
			else
			{
				data_not_ready=1;
				ChannelIndex=0;//遇到无效脉冲，重新开始
			}
			LastCapture=CurrentCapture;
		}
	}
}

#if UsePIDDebugMode==1
extern OS_EVENT *Sem_PIDDebug;

/* PID单生产者、调试任务单消费者；队列满时不阻塞控制。 */
static PIDDebugFrame pid_debug_queue[PID_DEBUG_QUEUE_DEPTH];
static uint8_t pid_debug_head=0;
static uint8_t pid_debug_tail=0;
static uint8_t pid_debug_count=0;

static void PIDDebug_Publish(const DataFrame *sample,const float rate[3],
                             const float p[3],const float integral[3],const float d[3],
                             const uint16_t pwm[4],uint8_t arm_state,
                             uint8_t active,uint8_t sample_valid,float dt)
{
#if OS_CRITICAL_METHOD==3u
	OS_CPU_SR cpu_sr=0u;
#endif
	static uint8_t clock_started=0;
	static uint32_t last_cycles=0;
	static uint32_t remaining_cycles=0;
	static uint32_t timestamp_ms=0;
	static uint32_t sequence=0;
	static uint32_t dropped=0;
	uint32_t cycles=DWT->CYCCNT;
	uint32_t delta;
	uint8_t accepted=0;
	PIDDebugFrame snapshot;

	if(!clock_started)
	{
		last_cycles=cycles;
		clock_started=1;
	}
	else
	{
		delta=(uint32_t)(cycles-last_cycles);
		last_cycles=cycles;
		timestamp_ms+=delta/84000UL;
		remaining_cycles+=delta%84000UL;
		if(remaining_cycles>=84000UL)
		{
			++timestamp_ms;
			remaining_cycles-=84000UL;
		}
	}

	snapshot.timestamp_ms=timestamp_ms;
	snapshot.sequence=++sequence;
	snapshot.dropped=dropped;
	snapshot.axis=PID_DEBUG_AXIS;
	snapshot.arm_state=arm_state;
	snapshot.control_active=active;
	snapshot.sample_valid=(uint8_t)(sample_valid&&sample!=0);
	snapshot.actual_rate=snapshot.sample_valid?sample->gyro[PID_DEBUG_AXIS]:0.0f;
	snapshot.target_rate=0.0f;
	snapshot.p=0.0f;
	snapshot.i=0.0f;
	snapshot.d=0.0f;
	snapshot.dt_us=0;
	for(int motor=0;motor<4;motor++) snapshot.pwm[motor]=ESC_PULSE_MIN;
	if(active)
	{
		snapshot.target_rate=rate[PID_DEBUG_AXIS];
		snapshot.p=p[PID_DEBUG_AXIS];
		snapshot.i=integral[PID_DEBUG_AXIS];
		snapshot.d=d[PID_DEBUG_AXIS];
		for(int motor=0;motor<4;motor++) snapshot.pwm[motor]=pwm[motor];
		if(isfinite(dt)&&dt>0.0f)
		{
			if(dt>=0.065535f) snapshot.dt_us=65535U;
			else snapshot.dt_us=(uint16_t)(dt*1000000.0f);
		}
	}

	OS_ENTER_CRITICAL();
	if(pid_debug_count<PID_DEBUG_QUEUE_DEPTH)
	{
		pid_debug_queue[pid_debug_head]=snapshot;
		pid_debug_head=(uint8_t)((pid_debug_head+1U)%PID_DEBUG_QUEUE_DEPTH);
		++pid_debug_count;
		accepted=1;
	}
	OS_EXIT_CRITICAL();
	if(accepted) OSSemPost(Sem_PIDDebug);
	else ++dropped;
}

void PIDDebugTask(void *p_arg)
{
#if OS_CRITICAL_METHOD==3u
	OS_CPU_SR cpu_sr=0u;
#endif
	INT8U err;
	uint8_t available;
	PIDDebugFrame snapshot;
	(void)p_arg;

	while(1)
	{
		OSSemPend(Sem_PIDDebug,0,&err);
		if(err!=OS_ERR_NONE) continue;
		available=0;
		OS_ENTER_CRITICAL();
		if(pid_debug_count!=0)
		{
			snapshot=pid_debug_queue[pid_debug_tail];
			pid_debug_tail=(uint8_t)((pid_debug_tail+1U)%PID_DEBUG_QUEUE_DEPTH);
			--pid_debug_count;
			available=1;
		}
		OS_EXIT_CRITICAL();
		if(available) SendPIDDebugFrame(&snapshot);
	}
}
#endif

/*校准模式始终上锁；工作/调试模式均需完成解锁流程
 *
 *解锁:油门不高于ESC_ARM_LOW_THROTTLE，正偏航保持ESC_ARM_HOLD_MS(ms)，然后保持低油门并将偏航回中;
 *上锁:低油门下，反向偏航保持ESC_DISARM_HOLD_MS(ms);
 *超时:遥控数据超过ESC_RC_TIMEOUT_MS(ms)或姿态数据超过ESC_ATTITUDE_TIMEOUT_MS(ms)，重新上锁.
 */
void PIDTask(void *p_arg)
{
	#if OS_CRITICAL_METHOD==3u
	OS_CPU_SR cpu_sr=0u;
	#endif

	(void)p_arg;
	INT8U err;

	enum {ESC_LOCKED,ESC_WAIT_YAW_CENTER,ESC_ARMED} arm_state=ESC_LOCKED;
	uint8_t gesture_active=0;
	uint32_t gesture_start=0;
	uint8_t receiver_ready=0;
	uint32_t last_target_timestamp=0;
	uint8_t input_ready;
	uint8_t sample_valid;
	uint8_t low_throttle;
	uint8_t gesture_requested;
	uint32_t gesture_hold_ms;
	uint32_t now;
	float yaw_command;

	const uint32_t rc_timeout_cycles=ESC_RC_TIMEOUT_MS*84000UL;
	const uint32_t attitude_timeout_cycles=ESC_ATTITUDE_TIMEOUT_MS*84000UL;
	const INT16U attitude_wait_ticks=(INT16U)((ESC_ATTITUDE_TIMEOUT_MS*OS_TICKS_PER_SEC+999UL)/1000UL);

	DataFrame pid_dataframe;
	Target pid_target;
	uint32_t dt_timestamp=0;
	uint32_t last_dt_timestamp=0;
	float dt=0.0f;
	uint8_t firstexec=1;
	uint8_t first_outer_or_inner=1;
	float last_yaw=0.0f;
	
#if INNER_LOOP_PARAMETER_TUNING!=1
	uint8_t outer_count_target=INNER_AND_OUTER_LOOP_EXECUTION_FREQUENCY_RATIO;
	uint8_t outer_count=INNER_AND_OUTER_LOOP_EXECUTION_FREQUENCY_RATIO;
#endif

	/*外环变量*/
	float w_target[3];
#if INNER_LOOP_PARAMETER_TUNING!=1
	float outer_err[3];
#if UseOptimizedOuterLoop==1
	float tmp_data[3];
#endif
#endif

	/*内环变量*/
	float last_inner_gyro[3];
	float inner_err[3];
	float result_p[3];
	float result_i[3];
	float result_d[3];
	float inner_output[3];

	/*电机输出部分的变量*/
	float esc_value[4];
	uint16_t final_result[4];

	while(1)
	{
		input_ready=0;
		sample_valid=0;
		low_throttle=1;
		OSSemPend(Sem_Attitude_Ready,attitude_wait_ticks,&err);
		if(err==OS_ERR_NONE)
		{
			OS_ENTER_CRITICAL();
			pid_target=target;
			pid_dataframe=dataframe;
			OS_EXIT_CRITICAL();

			now=DWT->CYCCNT;
			/* 至少观察到一帧新的遥控数据，才承认遥控已就绪。 */
			if(pid_target.timestamp!=last_target_timestamp)
			{
				last_target_timestamp=pid_target.timestamp;
				receiver_ready=1;
			}
			//姿态样本有效性独立于遥控和电机控制模式。
			sample_valid=((uint32_t)(now-pid_dataframe.timestamp)<=attitude_timeout_cycles &&
				isfinite(pid_dataframe.roll) && isfinite(pid_dataframe.pitch) &&
				isfinite(pid_dataframe.yaw));
			for(int i=0;i<3;i++)
			{
				if(!isfinite(pid_dataframe.gyro[i])) sample_valid=0;
			}
			input_ready=(UseMotorControl==1 && receiver_ready && sample_valid &&
				(uint32_t)(now-pid_target.timestamp)<=rc_timeout_cycles &&
				isfinite(pid_target.throttle) && isfinite(pid_target.d_yaw) &&
				isfinite(pid_target.target_roll) && isfinite(pid_target.target_pitch));
		}

		if(!input_ready)	//失联、姿态超时或校准模式都回到上锁状态
		{
			arm_state=ESC_LOCKED;
			gesture_active=0;
			receiver_ready=0;
		}
		else
		{
			low_throttle=(pid_target.throttle<=ESC_ARM_LOW_THROTTLE);
			yaw_command=ESC_ARM_YAW_DIRECTION*pid_target.d_yaw;

			if(arm_state==ESC_WAIT_YAW_CENTER)		//解锁手势完成后，仍需低油门并将偏航杆回中
			{
				if(!low_throttle||yaw_command<=-ESC_ARM_YAW_THRESHOLD*W_YAW_MAX)
				{
					arm_state=ESC_LOCKED;
				}
				else if(fabsf(yaw_command)<=ESC_ARM_YAW_CENTER*W_YAW_MAX)
				{
					arm_state=ESC_ARMED;
				}
			}
			else
			{
				if(arm_state==ESC_LOCKED)
				{
					gesture_requested=(low_throttle&&yaw_command>=ESC_ARM_YAW_THRESHOLD*W_YAW_MAX);
					gesture_hold_ms=ESC_ARM_HOLD_MS;
				}
				else
				{
					gesture_requested=(low_throttle&&yaw_command<=-ESC_ARM_YAW_THRESHOLD*W_YAW_MAX);
					gesture_hold_ms=ESC_DISARM_HOLD_MS;
				}

				if(!gesture_requested)
				{
					gesture_active=0;
				}
				else if(!gesture_active)
				{
					gesture_active=1;
					gesture_start=pid_target.timestamp;
				}
				else if((uint32_t)(pid_target.timestamp-gesture_start)>=gesture_hold_ms*84000UL)		//用遥控帧时间计时，重复使用同一旧帧不会推进手势
				{
					if(arm_state==ESC_LOCKED) arm_state=ESC_WAIT_YAW_CENTER;
					else arm_state=ESC_LOCKED;
					gesture_active=0;
				}
			}
		}

		if(!input_ready||arm_state!=ESC_ARMED||low_throttle)
		{
			ESCSetThrottle(ESC_PULSE_MIN,ESC_PULSE_MIN,ESC_PULSE_MIN,ESC_PULSE_MIN);
			firstexec=1;
			first_outer_or_inner=1;

#if INNER_LOOP_PARAMETER_TUNING!=1
			outer_count=outer_count_target;
#endif

			last_dt_timestamp=0;
			last_yaw=0.0f;
			for(int i=0;i<3;i++)
			{
				result_i[i]=0.0f;
				result_d[i]=0.0f;
				last_inner_gyro[i]=0.0f;
				inner_output[i]=0.0f;
				w_target[i]=0.0f;
			}
#if UsePIDDebugMode==1
			PIDDebug_Publish(sample_valid?&pid_dataframe:0,0,0,0,0,0,
			                 (uint8_t)arm_state,0,sample_valid,0.0f);
#endif
			continue;
		}

		if(firstexec)		//进入高油门控制第一拍，以当前姿态重新建立控制基准
		{
			firstexec=0;
			last_dt_timestamp=pid_dataframe.timestamp;
			last_yaw=pid_dataframe.yaw;
			for(int i=0;i<3;i++)
			{
				last_inner_gyro[i]=pid_dataframe.gyro[i];
				result_d[i]=0.0f;
			}
#if UsePIDDebugMode==1
			PIDDebug_Publish(&pid_dataframe,0,0,0,0,0,
			                 (uint8_t)arm_state,0,sample_valid,0.0f);
#endif
			continue;
		}

		dt_timestamp=pid_dataframe.timestamp;
		if(dt_timestamp==last_dt_timestamp) continue; //同一姿态帧不重复积分
		dt=(float)(uint32_t)(dt_timestamp-last_dt_timestamp)/84000000.0f;
		last_dt_timestamp=dt_timestamp;
		last_yaw=NewYaw(last_yaw+dt*pid_target.d_yaw);
		pid_target.target_yaw=last_yaw;

#if INNER_LOOP_PARAMETER_TUNING==1
		
		w_target[0]=TARGET_X;
		w_target[1]=TARGET_Y;
		w_target[2]=TARGET_Z;
		
#else

		//外环控制
		if(outer_count==outer_count_target||first_outer_or_inner)		//外环的执行频率控制
		{
			outer_count=1;
			
			outer_err[0]=pid_target.target_roll-pid_dataframe.roll;
			outer_err[1]=pid_target.target_pitch-pid_dataframe.pitch;
			outer_err[2]=NewYaw(pid_target.target_yaw-pid_dataframe.yaw);
			
#if UseOptimizedOuterLoop==1
			CalP(0,outer_err,tmp_data);
			w_target[0]=tmp_data[0]-sinf(pid_dataframe.pitch)*tmp_data[2];
			w_target[1]=cosf(pid_dataframe.roll)*tmp_data[1]+sinf(pid_dataframe.roll)*cosf(pid_dataframe.pitch)*tmp_data[2];
			w_target[2]=-sinf(pid_dataframe.roll)*tmp_data[1]+cosf(pid_dataframe.roll)*cosf(pid_dataframe.pitch)*tmp_data[2];
#else
			CalP(0,outer_err,w_target);
#endif
		}
		else
		{
			outer_count++;
		}

#endif
		
		//内环控制
		for(int i=0;i<3;i++)
		{
			inner_output[i]=0.0f;
		}
		
		CalError(pid_dataframe.gyro,w_target,inner_err);
		
		CalP(1,inner_err,result_p);
		if(!first_outer_or_inner)
		{
			CalD(pid_dataframe.gyro,dt,last_inner_gyro,result_d);
			
			for(int i=0;i<3;i++)
			{
				last_inner_gyro[i]=pid_dataframe.gyro[i];
			}
			
			CalI(inner_err,dt,result_i,pid_target.throttle,result_p,result_d,result_i);
			for(int i=0;i<3;i++)
			{
				inner_output[i]+=result_i[i];
				inner_output[i]+=result_d[i];
			}
		}
		else
		{
			for(int i=0;i<3;i++)
			{
				last_inner_gyro[i]=pid_dataframe.gyro[i];
				result_i[i]=0.0f;
				result_d[i]=0.0f;
			}
			first_outer_or_inner=0;
		}
		for(int i=0;i<3;i++)
		{
			inner_output[i]+=result_p[i];
		}
		
		//电机输出
		CalESCValue(pid_target.throttle,inner_output,esc_value);
		for(int i=0;i<4;i++)
		{
			final_result[i]=(uint16_t)Clip(esc_value[i],ESC_PULSE_MIN,ESC_PULSE_MAX);
		}
		ESCSetThrottle(final_result[2],final_result[0],final_result[3],final_result[1]);
#if UsePIDDebugMode==1
		PIDDebug_Publish(&pid_dataframe,w_target,result_p,result_i,result_d,final_result,
		                 (uint8_t)arm_state,1,sample_valid,dt);
#endif
	}
}
