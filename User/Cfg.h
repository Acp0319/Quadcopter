#ifndef CFG_H
#define CFG_H

/*USART1/蓝牙输出模式：三选一；调试模式仍需完成原有电调解锁流程*/
#define UART1_MODE_CALIBRATION  0U
#define UART1_MODE_WORK         1U
#define UART1_MODE_PID_DEBUG    2U
#define UART1_OUTPUT_MODE       UART1_MODE_PID_DEBUG
#define UseCalibrationMode      (UART1_OUTPUT_MODE==UART1_MODE_CALIBRATION)
#define UseWorkMode             (UART1_OUTPUT_MODE==UART1_MODE_WORK)
#define UsePIDDebugMode         (UART1_OUTPUT_MODE==UART1_MODE_PID_DEBUG)
#define UseMotorControl         (!UseCalibrationMode)

/*蓝牙模块的串口侧波特率需同步设置；USART1使用84MHz的PCLK2*/
#define BLUETOOTH_BAUD_RATE      115200UL

/*匿名V7.3单轴调参：0=FRD X/Roll，1=FRD Y/Pitch，2=FRD Z/Yaw*/
#define PID_DEBUG_AXIS          0U
#define PID_DEBUG_QUEUE_DEPTH   4U      //仅缓存调试数据，满时丢调试帧，不阻塞PID
#if UART1_OUTPUT_MODE>UART1_MODE_PID_DEBUG || PID_DEBUG_AXIS>2U
#error Invalid UART1 output mode or PID debug axis
#endif
#if PID_DEBUG_QUEUE_DEPTH<1U || PID_DEBUG_QUEUE_DEPTH>255U || BLUETOOTH_BAUD_RATE==0UL
#error Invalid PID debug queue depth or Bluetooth baud rate
#endif

/*USART2原有姿态验证开关，与USART1调试模式独立*/
#define UseTheHostComputerToVerifyAttitudeCalculation	1	//值为1时使用，否则不使用

/*数据校准的参数*/
#define ACCEL_BIAS_INIT		{0.002564f,-0.006268f,-0.015593f}
#define ACCEL_SCALE_INIT	{0.999281f,0.996111f,1.005028f}

#define	GYRO_BIAS_INIT		{-14.03f,-351.07f,103.68f}

#define MAG_BIAS_INIT		{-9.923814351e+01f,-7.050314769e+01f,-1.045750005e+01f}
#define MAG_MATRIX_INIT		{{1.825178090e-03f,-4.431658472e-05f,2.658000751e-05f},\
							 {-4.431658472e-05f,1.859377188e-03f,1.727562822e-05f},\
							 {2.658000751e-05f,1.727562822e-05f,2.194813414e-03f}}

/*坐标转换*/
#define FRD_RAW {{0,1,2},{1,0,2},{1,1,-1}}		//FRD[[0,i]]=[2,i]*RAW[[1,i]]

/*圆周率*/
#define PI 3.14159265358979323846f

/*MPU6050数字低通及输出分频*/
#define MPU6050_DLPF_CFG       4U    //0~6;默认4:陀螺仪20Hz,加速度计21Hz
#define MPU6050_SMPLRT_DIV     9U    //DLPF为1~6时，输出频率=1000/(1+分频值)，默认100Hz
//DLPF为0时基频为8kHz；修改分频后需同时核对采集节拍。
#if MPU6050_DLPF_CFG>6U||MPU6050_SMPLRT_DIV>255U
#error Invalid MPU6050 filter or sample rate configuration
#endif

/*D项一阶低通*/
#define PID_D_LPF_CUTOFF_HZ    10.0f //截止频率,Hz;应为正数,并结合控制频率调试

/*Madgwick参数*/
#define BETA 0.05f		//β控制纠偏强度

/*四元数转欧拉角时的奇异值判定阈值*/
#define EPSILON 1.0e-5f

/*最大横滚角(roll)、俯仰角(pitch)、偏航角角速度(dyaw)*/
#define ROLL_MAX	(PI/6.0f)
#define PITCH_MAX	(PI/6.0f)
#define W_YAW_MAX	(PI/3.0f)

/*PPM通道阈值*/
#define PPM_CHANNEL_MIN		1000
#define PPM_CHANNEL_MAX		2000
#define PPM_CHANNEL_MEAN	((PPM_CHANNEL_MIN+PPM_CHANNEL_MAX)/2)

/*电调阈值*/
#define ESC_PULSE_MIN  1000
#define ESC_PULSE_MAX  2000

/*设置内外环执行频率比*/
#define INNER_AND_OUTER_LOOP_EXECUTION_FREQUENCY_RATIO 1	//内环执行频率:外环执行频率，内环执行频率为100Hz，该值只能为正整数

/////////////////////////////////////////////////////////////////////////////
////////////////////////////////***PID参数***////////////////////////////////
/////////////////////////////////////////////////////////////////////////////

/*********************************外环参数**********************************/

#define		PID_OUTER_K_P_R					1.0f		//Kp,Roll
#define		PID_OUTER_K_P_P					1.0f		//Kp,Pitch
#define		PID_OUTER_K_P_Y					1.0f		//Kp,Yaw

#define		UseOptimizedOuterLoop			1			//若为1,则使用欧拉
														//角变化率转换之后
														//的角速度目标作为
														//外环输出；否则直
														//接使用欧拉角变化
														//率作为外环输出

/*********************************内环参数**********************************/

#define		PID_INNER_K_P_X					0.0f		//Kp,X
#define		PID_INNER_K_P_Y					0.0f		//Kp,Y
#define		PID_INNER_K_P_Z					0.0f		//Kp,Z
#define		PID_INNER_K_I_X					0.0f		//Ki,X
#define		PID_INNER_K_I_Y					0.0f		//Ki,Y
#define		PID_INNER_K_I_Z					0.0f		//Ki,Z
#define		PID_INNER_K_D_X					0.0f		//Kd,X
#define		PID_INNER_K_D_Y					0.0f		//Kd,Y
#define		PID_INNER_K_D_Z					0.0f		//Kd,Z

#define		PID_INNER_INTEGRAL_LIMIT_X		100.0f		//X轴积分限额
#define		PID_INNER_INTEGRAL_LIMIT_Y		100.0f		//Y轴积分限额
#define		PID_INNER_INTEGRAL_LIMIT_Z		100.0f		//Z轴积分限额

#define 	INNER_LOOP_PARAMETER_TUNING		1			//若该值为1,则启用
														//内环调参模式，目
														//标角速度将被设定
														//为固定值

#if INNER_LOOP_PARAMETER_TUNING==1

#define		TARGET_X						0.0f		//FRD机体系X轴目标角速度,rad/s
#define		TARGET_Y						0.0f		//FRD机体系Y轴目标角速度,rad/s
#define		TARGET_Z						0.0f		//FRD机体系Z轴目标角速度,rad/s

#endif

/////////////////////////////////////////////////////////////////////////////
////////////////////////////////***PID参数***////////////////////////////////
/////////////////////////////////////////////////////////////////////////////

/*IIC读取相关配置*/
#define I2C1_READ_POLL_LIMIT  100000UL		//每次等待的轮询次数上限
#define I2C1_READ_ERRORS      (I2C_SR1_AF|I2C_SR1_ARLO|I2C_SR1_OVR|I2C_SR1_TIMEOUT)

/*电调解锁相关配置*/
#define ESC_ARM_LOW_THROTTLE       0.05f     //归一化油门不大于此值时，视为低油门
#define ESC_ARM_YAW_THRESHOLD      0.8f      //偏航杆端点阈值，占W_YAW_MAX的比例
#define ESC_ARM_YAW_CENTER         0.1f      //偏航杆回中范围，占W_YAW_MAX的比例
#define ESC_ARM_YAW_DIRECTION      1.0f      //1.0f为正偏航解锁；-1.0f为反向
#define ESC_ARM_HOLD_MS            1000UL    //解锁手势保持时间，随后回中才解锁
#define ESC_DISARM_HOLD_MS         1000UL    //低油门下，反向偏航保持此时间后上锁
#define ESC_RC_TIMEOUT_MS          60UL      //遥控完整帧时间戳允许的最大年龄
#define ESC_ATTITUDE_TIMEOUT_MS    60UL      //姿态时间戳允许的最大年龄及等待时限

/*优先级定义*/
#define StartPrio  		6
#define BlueToothPrio	15
#define GY87Prio		14
#define ReceiverPrio	12
#define PIDPrio		13
#define PIDDebugPrio    16

/*任务栈大小定义*/
#define StartStkSize		128
#define BlueToothStkSize	128
#define GY87StkSize			256
#define ReceiverStkSize		128
#define PIDStkSize			256
#define PIDDebugStkSize     256

#endif
