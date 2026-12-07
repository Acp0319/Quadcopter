#ifndef TOOL_H
#define TOOL_H

#include "Cfg.h"

//存储传感器原始数据的结构体定义
typedef struct
{
	uint32_t timestamp;		//采集到数据的时间戳，其值为DWT->CYCCNT
	uint32_t mag_timestamp;	//磁力计数据有更新时更新此时间戳
	int16_t accel[3];		//加速度计数据
	int16_t gyro[3];		//陀螺仪数据
	int16_t mag[3];			//磁力计数据
} RawSensorFrame;

//存储传感器数据的结构体定义
typedef struct
{
	uint32_t timestamp;		//采集到数据的时间戳，其值为DWT->CYCCNT
	uint32_t mag_timestamp;	//磁力计数据有更新时更新此时间戳
	float accel[3];		//加速度计数据
	float gyro[3];		//陀螺仪数据
	float mag[3];			//磁力计数据
} SensorFrame;

//四元数
typedef struct
{
	float w;
	float x;
	float y;
	float z;
} Quaternion;

//欧拉角
typedef struct
{
	float roll;
	float pitch;
	float yaw;
} EulerAngles;

//错误类型定义
typedef enum
{
	ERR_NEW_QUATERNION_NORM_EQUAL_0_WHEN_ACCEL_NORM_EQUAL_0,			//GY87Task,当加速度计数据无效时，仅使用陀螺仪数据更新四元数，但更新后新四元数的模长为0
	ERR_NEW_QUATERNION_NORM_EQUAL_0,									//GY87Task,新的四元数的模长为0
	ERR_ACCEL_NORM_EQUAL_0_WHEN_INITIALIZE_QUATERNION,					//GY87Task->InitializeQuaternion(),初始化四元数时，加速度计数据无效
	ERR_M_LEV_NORM_EQUAL_0_WHEN_INITIALIZE_QUATERNION,					//GY87Task->InitializeQuaternion(),初始化四元数时，磁力计数据水平分量为0
	ERR_W_B_NORM_EQUAL_0_WHEN_INITIALIZE_QUATERNION,					//GY87Task->InitializeQuaternion(),初始化四元数时，w_b模长为0，无法确定参考系
	ERR_DEFAULT_WHEN_SWITCH,											//GY87Task->InitializeQuaternion(),初始化四元数时，switch()进入default分支
																		//PIDTask->CalP(),计算P项时，switch()进入default分支
	ERR_INITIALIZED_QUATERNION_NORM_EQUAL_0,							//GY87Task->InitializeQuaternion(),初始化四元数时，初始化的四元数模长为0
	ERR_IIC_READ_REGISTERS_FAILED_IN_GYRO,								//GY87Task->Read_MPU6050_Gyro_Values,通过IIC读取陀螺仪数据时失败
	ERR_IIC_READ_REGISTERS_FAILED_IN_ACCEL,								//GY87Task->Read_MPU6050_Accel_Values,通过IIC读取加速度计数据时失败
	ERR_IIC_READ_REGISTERS_FAILED_IN_MAG_DATA_REFRESH_FLAG,				//GY87Task->Read_HMC5883L_Values,通过IIC读取磁力计数据更新标志时失败
	ERR_IIC_READ_REGISTERS_FAILED_IN_MAG,								//GY87Task->Read_HMC5883L_Values,通过IIC读取磁力计数据时失败
	ERR_IIC_READ_REGISTERS_FAILED_WHEN_READ_I2C_MST_EN,					//BSP()->GY87Init()->MPU6050_Init(),通过IIC读取I2C_MST_EN时失败
	ERR_IIC_READ_REGISTERS_FAILED_WHEN_READ_I2C_BYPASS_EN,				//BSP()->GY87Init()->MPU6050_Init(),通过IIC读取I2C_BYPASS_EN时失败
	ERR_IIC_READ_REGISTERS_FAILED_WHEN_READ_IDENTIFICATION_REGISTERS,	//BSP()->GY87Init()->HMC5883L_Init(),通过IIC读取HMC5883L的识别寄存器时失败
	ERR_IDENTIFICATION_REGISTERS_VALUE_NOT_EQUAL_H43_IN_HMC5883L,		//BSP()->GY87Init()->HMC5883L_Init(),读取到HMC5883L的识别寄存器的值不是"H43"
	ERR_IIC_READ_REGISTERS_FAILED_IN_MPU_FRAME,							//MPU6050数据就绪标志或整帧读取失败

	//Add here
	
	ERR_NOT_DEFINED														//ErrorHandle(),处理错误时遇到未知错误，进入了default分支
} ErrorType;

//PPM通道值
typedef struct
{
	uint32_t timestamp;
	uint16_t PPMChannels[8];			/*通道1:副翼(Roll);通道2:升降(Pitch);通道3:油门;通道4:方向(Yaw);
										 *通道5~8:辅助通道
										 */
} RawPPMInfo;

//包含目标姿态的结构体
typedef struct
{
	uint32_t timestamp;
	float target_roll;
	float target_pitch;
	float target_yaw;
	float d_yaw;
	float throttle;
} Target;

//PID从GY87任务处获取的信息
typedef struct
{
	uint32_t timestamp;
	float gyro[3];
	float roll;
	float pitch;
	float yaw;
} DataFrame;

#if UsePIDDebugMode==1
/*同一轮PID的调试快照，速率为rad/s，P/I/D及PWM为us。
 *无效测量由sample_valid标记；未启用控制时，目标/PID为0、PWM为最小值。
 */
typedef struct
{
    uint32_t timestamp_ms;
    uint32_t sequence;
    uint32_t dropped;
    float target_rate;
    float actual_rate;
    float p;
    float i;
    float d;
    uint16_t pwm[4];       //逻辑电机M1/2/3/4，对应PA9/PA11/PA8/PA10
    uint16_t dt_us;
    uint8_t axis;
    uint8_t arm_state;     //0上锁，1等待偏航回中，2解锁
    uint8_t control_active;
    uint8_t sample_valid;
} PIDDebugFrame;
void SendPIDDebugFrame(const PIDDebugFrame* frame); //USART1：F1+F2+FB，一组64字节
#endif

/*以下为与I2C相关的工具函数*/
void I2C_Start(void);							//发送起始位
void I2C_Stop(void);							//发送停止位
void I2C_Send_Addr(uint8_t Addr,uint8_t RW);	/*发送地址,Addr代表7位地址;RW代表读或者写,读为1,写为0
												 */
void I2C_Send_Byte(uint8_t data);				//发送字节,data为要发送的数据
static uint8_t I2C1_ReadWaitFlag(uint32_t flag);
static uint8_t I2C1_ReadWaitIdle(void);
static void I2C1_ReadClearAddr(void);
uint8_t I2C_Receive_Byte(void);					/*接收字节数据,作为返回值,要求ACK已使能,在
												 *本项目中,ACK已经在I2C1_Init()中使能
												 */
uint8_t I2C_Receive_Byte_NACK(void);			/*接收最后一个字节需发送NACK,所以单独使用一个函数,该函数
												 *接收一个字节的数据并发送NACK
												 */
uint8_t I2C_Read_Registers(uint8_t addr7,uint8_t reg,uint8_t* buf,uint8_t len);/*读取寄存器数据，可以处理长度为1B或大于等于3B的数据读取。
																			 *addr7为7位设备地址，reg为要读取数据的起始寄存器地址，
																			 *buf为数据读取后的存放位置，len表示读取len B的数据
																			 */
uint8_t Read_MPU6050_Frame(RawSensorFrame* raw); /*检查DATA_RDY并连续读取14字节。
                                                *返回1时更新加计、陀螺和时间戳；未就绪返回0，不改输出。
                                                */
void Read_MPU6050_Gyro_Values(int16_t* x,int16_t* y,int16_t* z);			/*读取MPU6050陀螺仪数据到内存
																			 *指针x、y、z指向的变量分别用
																			 *于接收X、Y、Z轴的数据
																			 */
void Read_MPU6050_Accel_Values(int16_t* x,int16_t* y,int16_t* z);			/*读取MPU6050加速度计数据到内存
																			 *指针x、y、z指向的变量分别用
																			 *于接收X、Y、Z轴的数据
																			 */
uint8_t Read_HMC5883L_Values(int16_t* x,int16_t* y,int16_t* z);				/*读取HMC5883L磁力计数据到内存
																			 *指针x、y、z指向的变量分别用
																			 *于接收X、Y、Z轴的数据。
																			 *返回值：
																			 *0x01:磁力计数据已更新，读取成功
																			 *0x00:磁力计数据未更新，没有读取
																			 */

/*以下为与延时函数相关的工具函数*/
void Delay_us(uint32_t time);
void Delay_ms(uint32_t time);
void Delay_s(uint32_t time);

/*以下为与蓝牙发送相关的工具函数*/
uint32_t Serial_Pow(uint32_t x,uint32_t y);					//计算x^y
void Serial_SendByte(uint8_t Byte);							//通过蓝牙发送一个字节的数据
void Serial_SendNumber(uint32_t Number,uint8_t Length) ;	//通过蓝牙发送一个Length位的数字Number
void Serial_SendFloat(float value);							//通过蓝牙发送一个浮点数
void Serial_SendString(char *String);						//通过蓝牙发送一个字符串
void Serial_SendInt16(int16_t num);							//通过蓝牙发送一个int16_t的数据
void DataTransfer(RawSensorFrame rawdata,SensorFrame data,Quaternion q,EulerAngles e);		/*通过蓝牙发送(原始)数据
																							 *rawdata是包含要发送的原始数据的结构体
																							 *data是包含要发送的数据的结构体
																							 */

/*以下为与设置电机转速相关的工具函数*/
void ESCSetThrottle(uint16_t PA8throttle,uint16_t PA9throttle,uint16_t PA10throttle,uint16_t PA11throttle);

/*以下为验证设置的油门信号是否合法的函数*/
void AssertThrottle(uint16_t* throttle);

/*以下为错误处理函数*/
void ErrorHandle(ErrorType errtype);
void ErrorLED(ErrorType errtype);		/*LED按照错误的类型相应地闪烁
										 *LED先(亮0.5s->灭0.5s)*(errtype+1)次，然后灭3s，如此循环
										 */

/*以下为与矩阵运算相关的函数*/
void Cal_3_3_plus_3_1(float A[3][3],float b[3],float result[3]);			/*计算3*3矩阵与3*1矩阵的乘积
																			 *参数说明：
																			 *A:参与计算的3*3矩阵
																			 *b:参与计算的3*1矩阵
																			 *result:计算结果
																			 */
void Transpose(float m[3][3],float result[3][3]);							/*计算矩阵的转置矩阵
																			 *参数说明：
																			 *m:指向待转置的矩阵
																			 *result:指向转置后的矩阵
																			 *
																			 *Attention:
																			 *本函数不支持m与result相等，不能实现原地转置
																			 *
																			 */

/*以下为校准数据及单位换算的函数*/
void CalibrationAndUnitConversion(RawSensorFrame raw,SensorFrame* corrected);	/*完成数据校准以及单位换算
																			 *参数说明：
																			 *raw:待操作的数据
																			 *corrected:指向修正后的数据
																			 */
																			 
/*以下为与坐标转换相关的函数*/
void RawToFRD(SensorFrame* raw,SensorFrame* result);			/*将原始传感器坐标转换到FRD坐标
																 *参数说明：
																 *raw:指向包含转换前的坐标的数据结构的指针
																 *result:指向包含转换后的坐标的数据结构的指针
																 */
																 
/*以下为与四元数计算相关的函数*/
void InitializeQuaternion(Quaternion* q,SensorFrame data);		/*初始化四元数
																 *参数说明：
																 *q:指向存放四元数值的指针
																 *data:包含传感器数据的结构体
																 */
void QuaternionMulC(Quaternion* a,float c,Quaternion* result);		/*计算常量与四元数的积
																	 *参数说明：
																	 *a:指向参与计算的四元数的指针
																	 *c:参与计算的常量
																	 *result:指向结果四元数的指针
																	 *
																	 *Attention:
																	 *本函数支持a与result相等，以实现原地计算
																	 *
																	 */
void QuaternionMul(Quaternion* a,Quaternion* b,Quaternion* result);		/*计算四元数乘法
																		 *参数说明：
																		 *a:指向参与计算的第一个四元数的指针
																		 *b:指向参与计算的第二个四元数的指针
																		 *result:指向计算结果的指针
																		 *
																		 *Attention:
																		 *1.a和b的位置一般不可交换
																		 *2.本函数支持result与a或b二者之一相等
																		 *
																		 */
void MatrixOfQuaternion(Quaternion* q,float Rq[3][3]);					/*计算四元数对应的旋转矩阵
																		 *参数说明：
																		 *q:欲计算旋转矩阵的四元数
																		 *Rq:指向计算完成的旋转矩阵的指针
																		 */
																		 
/*以下为与向量或四元数操作相关的函数*/
float VectorDotProduct(float a[3],float b[3]);					/*计算两个向量的内积
																 *参数说明：
																 *a:指向参与计算的向量a
																 *b:指向参与计算的向量b
																 *返回值:内积结果
																 */
void VectorCrossProduct(float a[3],float b[3],float result[3]);	/*计算两个向量的外积
																 *参数说明：
																 *a:指向参与计算的向量a
																 *b:指向参与计算的向量b
																 *result:指向外积结果的指针
																 *
																 *Attention:
																 *本函数支持result与a或b二者之一相等
																 *
																 */
uint8_t NormVector(float m[3],float result[3]);					/*归一化向量
																 *参数说明：
																 *m:指向待归一化向量的指针
																 *result:指向归一化之后的向量的指针
																 *返回值:0x00代表模长为0，出错；0x01代表计算正常
																 *
																 *Attention:
																 *本函数支持m与result相等，以实现原地修改
																 *
																 */
uint8_t NormQuaternion(Quaternion* q,Quaternion* result);		/*归一化四元数
																 *参数说明：
																 *q:指向待归一化的四元数的指针
																 *result:指向归一化之后的四元数的指针
																 *
																 *Attention:
																 *本函数支持q与result相等，以实现原地修改
																 *返回值:0x00代表模长为0，出错；0x01代表计算正常
																 *
																 */
																 
/*以下为与欧拉角相关的工具函数*/
void QuaternionToEulerAngles(float Rq[3][3],EulerAngles* e);	/*四元数转欧拉角
																 *参数说明：
																 *Rq:指向旋转矩阵，该旋转矩阵与欧拉角对应
																 *e:指向计算出的欧拉角
																 */
																 
/*以下为其它工具函数*/
uint8_t MaxValueIndex(float* arr,uint8_t len);		/*返回一个数组中最大值的下标
													 *参数说明：
													 *arr:指向这个数组的指针
													 *len:数组长度
													 */
void UpdateUnitvectorMag(float Rq[3][3],float mag[3],float result[3]);		/*更新参考磁场向量b
																			 *参数说明：
																			 *Rq:旋转矩阵，上一时刻四元数对应的旋转矩阵
																			 *data:指向包含传感器数据的指针
																			 *result:指向更新后的b
																			 */
void CalJAccel(Quaternion* q,float J[3][4]);		/*计算加速度计数据对应的雅可比矩阵
													 *参数说明：
													 *q:指向四元数的指针
													 *J:指向计算后的雅可比矩阵
													 */
void CalJMag(Quaternion* q,float b[3],float J[3][4]);		/*计算磁力计数据对应的雅可比矩阵
															 *参数说明：
															 *q:指向四元数的指针
															 *b:参考磁场方向
															 *J:指向计算后的雅可比矩阵
															 */
float Clip(float a,float leftclip,float rightclip);			/*数据范围限制
															 *若a<leftclip，则返回leftclip；
															 *若a>rightclip，则返回rightclip；
															 *否则返回a
															 */
uint32_t Clip_int(uint32_t a,uint32_t leftclip,uint32_t rightclip);			/*数据范围限制
																			 *若a<leftclip，则返回leftclip；
																			 *若a>rightclip，则返回rightclip；
																			 *否则返回a
																			 */
															 
/*以下为与上位机通信相关的函数*/
#if UseTheHostComputerToVerifyAttitudeCalculation==1
void HostComputerInit(void);                          //USART2：PA2/PA3，115200波特率，8N1
void HostComputerSendByte(uint8_t data);              //向ST-LINK虚拟串口发送一个字节
void HostComputerSendAttitude(EulerAngles attitude);  /*发送匿名V7的0x03欧拉角帧
                                                       *attitude为磁NED参考系、FRD机体系下的ZYX欧拉角，单位rad
                                                       *调用前须已完成姿态初始化；帧内角度转换为0.01度整数
                                                       */
#endif

/*以下为与PID相关的函数*/
float NewYaw(float newyaw);		/*计算新的偏航角(yaw)
								 *参数说明：
								 *newyaw:该值等于lastyaw+dt*d_yaw
								 *返回值:位于[-π,π)之间的有效偏航角
								 */
void CalError(float cur[3],float target[3],float result[3]);		/*计算误差值
																	 *参数说明：
																	 *cur:指向当前值的指针
																	 *target:指向目标值的指针
																	 *result:指向误差计算结果的指针
																	 *
																	 *Attention:
																	 *本函数支持result与cur或target相等
																	 *
																	 */
void CalP(uint8_t type,float err[3],float result[3]);				/*计算P项
																	 *参数说明：
																	 *type:0或1，0代表外环，1代表内环
																	 *err:指向误差数组
																	 *result:指向结果数组
																	 *
																	 *Attention:
																	 *本函数支持err与result相等
																	 *
																	 */
void CalI(float err[3],float dt,float last_i[3],float throttle,float result_p[3],float result_d[3],float result[3]);	/*计算I项
																														 *参数说明：
																														 *err:指向误差数组
																														 *dt:时间间隔
																														 *last_i:指向上一次的积分结果
																														 *throttle:油门值
																														 *result_p:本轮的P调节结果
																														 *result_d:本轮的D调节结果
																														 *result:指向本次积分结果
																														 *
																														 *Attention:
																														 *本函数支持last_i与result相等，以实现原地修改
																														 *
																														 */
void CalD(float gyro[3],float dt,float last_gyro[3],float result[3]); /*实测角速度负微分及一阶低通
                                                                    *gyro、last_gyro：当前/上一帧FRD角速度，rad/s
                                                                    *dt：实际时间间隔，s
                                                                    *result：输入上一帧滤波D，原地更新为本帧D，单位us
                                                                    *无效dt或非有限输入会清零D；本函数不改last_gyro。
                                                                    */
void CalESCValue(float throttle,float inner_output[3],float result[4]);		/*根据油门值和内环输出，计算每个电机应该下发的阈值
																			 *参数说明：
																			 *throttle:油门值
																			 *inner_output:指向内环输出的数组
																			 *result:每个电机应该下发的阈值，result[0]~result[3]分别对应电机1~电机4
																			 *
																			 *Attention:
																			 *1.本函数不会进行输出限幅，即使最终计算出的阈值不在区间[ESC_PULSE_MIN,ESC_PULSE_MAX]内
																			 *2.本函数基于main.c中描述的电机位置图编写，若电机摆放位置不同，则本函数无效
																			 *
																			 */
#endif
