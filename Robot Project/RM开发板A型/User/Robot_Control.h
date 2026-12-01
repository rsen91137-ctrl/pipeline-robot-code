#ifndef __Robot_Control_h__
#define __Robot_Control_h__

#include "main.h"
#include "can.h"
#include "dma.h"
#include "i2c.h"
#include "usart.h"
#include "gpio.h"
#include "drv_bsp.h"
#include "dvc_serialplot.h"
#include "dvc_motor.h"
#include "stdio.h"
#include "oled.h"
#include "string.h"
#include "math.h"
#include "Scan_Sync.h"
#include "Scan_Log.h"

#define ANGLE_TO_RADS (PI / 180.0f)
#define RADS_TO_RPM (60.0f / (2.0f * PI))

#define RADIUS 0.018f //驱动轮半径 暂时填0.0018
#define MOTOR_WHEEL_OMEGA_RATIO 1.0f //3508角速度与驱动轮角速度之比

#define MOTOR3_DERECTION_SYMBOL (+1.0f) 
/*设前端电机motor3将螺母向正方向移动(从零点向下 拉开力臂 即正向移动,向零点靠近 收缩力臂 即反向移动)需要设置的速度与角度正负号
 例如实际安装后 目标设为+45 实际可能是反方向运动
  所以先设定方向 假设它们相同 方便修改*/

#define MOTOR4_DERECTION_SYMBOL (+1.0f) 
//同上

#if 0 //已作废: 机械调零与管径自适应方案取消(调零 自适应 余量 角度控制 张角计算) 代码保留备查 不参与编译

#define FRONT_ANGLE_MINIMUM 20.0f //前端力臂最小夹角 角度制
#define FRONT_ANGLE_MAXIMUM 120.0f //前端力臂最大夹角 角度制
#define FRONT_LENGTH 0.1f //前端力臂长度 转轴到轮心 单位米
#define FRONT_NODE_LENGTH 0.05f //前端弹簧连接支点到转轴距离 单位米
#define FRONT_ZERO_POINT 0.03f //前端丝杆零点到转轴距离 单位米

#define REAR_ANGLE_MINIMUM 20.0f //后端类似
#define REAR_ANGLE_MAXIMUM 120.0f
#define REAR_LENGTH 0.1f
#define REAR_NODE_LENGTH 0.05f
#define REAR_ZERO_POINT 0.03f

#define SETZEROSPEED 2.0f //调零螺母正向移动,电机角速度 单位rad/s
#define BACKSPEED 2.0f //螺母触点后回退,电机角速度 单位rad/s

#define SPRING_ORIGINAL_LENGTH 0.1f //弹簧原长 单位米
#define ROUNDDISTANCE 0.004f //丝杆转一圈螺母上升高度 单位米
#define DISTANCE_TO_ROUND (1.0f / ROUNDDISTANCE) //路程转换为圈数
#define TOTAL_LENGTH 0.15f //力臂总长(转轴到轮心) 单位米

#define EXTRA 0 //角度余量 用于压紧

#define LIMIT 0.005 //初始化或调零要求的机器人的速度阈值

#endif //已作废部分结束

#define ROTATION_DIS_MEASURE_DATA_MAX_LENGTH 112 //USART6一次最多接收的字节数 为测距帧长度7的整数倍

#define SCAN_LINK_TIMEOUT_MS 200U //测距链路看护: 要测距却这么久没收到一帧就重发START 正常每1ms就有一帧

#define OFFLINE_TIMEOUT_MS 15000U //上位机心跳超时时间 上位机每5秒发一次Online 连续丢3次判定为断线

/* 上位机链路: 串口2(57600) -> LR24-F无线数传电台 -> 电脑
 * 真正的瓶颈是电台的透传速率 不是串口波特率:
 *   LR24-F默认透传速率2.4K字节/秒 而且是上下行共用的
 *   串口57600每秒能送进去约5700字节 送进去的比电台发得出去的多 多出来的在电台里越堆越多
 *   表现为曲线越来越滞后 上位机的命令也被堵在后面 最后丢数据
 * 所以往上位机发的总量按电台速率限流 只用七成 留三成给上位机下发的命令和电台自身的开销
 * 在微空助手里把电台改成4K/8K/20K时 这里同步改
 *   (电台手册要求: 8K时串口至少115200 20K时921600 这时还要在CubeMX里改USART2的波特率 上位机软件也要改) */
#define HOST_LINK_AIR_RATE_BPS 2400U //电台透传速率 字节/秒
#define HOST_LINK_UPLINK_BUDGET_BPS (HOST_LINK_AIR_RATE_BPS * 7U / 10U) //往上位机发的预算 字节/秒
#define HOST_LINK_BURST_BYTES 256U //允许一次连续发出的最大字节数 不让电台缓冲一下子堆太多

#define PLOT_FRAME_BYTES 49U //串口绘图一帧 帧头1字节+12个float
#define PLOT_PERIOD_MS 50U //串口绘图发送间隔 每秒20帧约1000字节 在2.4K电台上留有余量 原来20ms一帧要2450字节/秒 超过了电台速率

#define SCAN_UPLINK_FRAME_HEADER 0xAC //测点回传帧头
#define SCAN_UPLINK_RECORDS_PER_FRAME 12 //每帧回传的测点数 12×20+4=244字节 不能超过串口发送缓冲区256字节
#define SCAN_UPLINK_FRAME_BYTES (4U + SCAN_UPLINK_RECORDS_PER_FRAME * sizeof(Struct_Scan_Record)) //帧头 个数 测点 2字节CRC
#define SCAN_UPLINK_SAMPLE_RATE_HZ 1000U //测距板的采样率 与测距板SCAN_SAMPLE_RATE_HZ一致
/* 回传抽稀 每N个测点回传1个 N按预算自动算: 默认2.4K电台时N=13 即每秒回传约77个测点(300rpm时每圈约15个)
 * 只用于实时预览 每个测点都完整地写在SD卡里 */
#define SCAN_UPLINK_DECIMATION ((SCAN_UPLINK_SAMPLE_RATE_HZ * SCAN_UPLINK_FRAME_BYTES + SCAN_UPLINK_RECORDS_PER_FRAME * HOST_LINK_UPLINK_BUDGET_BPS - 1U) \
                                / (SCAN_UPLINK_RECORDS_PER_FRAME * HOST_LINK_UPLINK_BUDGET_BPS))


extern float Robot_Move_Target_Delta_Distance; // 记录上位机 ta：本次要走的距离差（米） 便于串口绘图显示距离
extern float Robot_Move_Start_Angle;             // 记录每次移动距离ta指令发出后的起始角度，便于计算当前距离
extern float motor3_Target_Delta_Revolutions;
extern float motor3_Start_Angle;
extern float motor4_Target_Delta_Revolutions;
extern float motor4_Start_Angle;

// float Robot_Target_Distance, Robot_Now_Distance, Robot_Target_Speed, Robot_Now_Speed,
//       Rotate_Target_Angle, Rotate_Now_Angle, Rotate_Target_Speed, Rotate_Now_Speed,
//       Wheel_Omega_Ratio, //M3508角速度与后轮角速度之比
//       Wheel_Radius //后轮半径 单位米

      ;

#if 0 //已作废: 机械调零与管径自适应方案取消(调零 自适应 余量 角度控制 张角计算) 代码保留备查 不参与编译

//调零开关
enum Zero_State
{
    ZERO_WAIT_PRESS,  // 等待按下
    ZERO_BACKING,     // 已按下，正在反转退出
    ZERO_DONE        // 已松开，调零完成
};

#endif //已作废部分结束

typedef enum{
    M3508,
    GM6020,
    M2006_Front, //motor3
    M2006_Rear //motor4
}Motor_Name;

#if 0 //已作废: 机械调零与管径自适应方案取消(调零 自适应 余量 角度控制 张角计算) 代码保留备查 不参与编译

extern Zero_State zero3_state;
extern Zero_State zero4_state;

#endif //已作废部分结束

extern int IfPlotSending , IfsychroDataSending; //数据传回标志位


extern Class_Serialplot serialplot;
extern Class_Motor_C620 motor; 
extern Class_Motor_GM6020 motor2; 
extern Class_Motor_C610 motor3;
extern Class_Motor_C610 motor4;

extern volatile float Rotation_Measured_Distance_mm; //L432KC开发板测距返回数据 单位mm -1表示无效


/**
 * @brief 要找函数别傻乎乎的跑去control.c里面翻半天 control.h里面已经整理的非常有条理了 对准你要看或改的函数按下F12就行
 * 
 */

//初始化
void Robot_Control_Init(Class_Motor_C620 &motor, Class_Motor_GM6020 &motor2 , Class_Motor_C610 &motor3 , Class_Motor_C610 &motor4);


//PID参数调节
void Set_M3508_Omega_PID_Parameters(float Omega_Kp, float Omega_Ki, float Omega_Kd, float Omega_Kf, Class_Motor_C620 &motor);

void Set_M3508_Angle_PID_Parameters(float Angle_Kp, float Angle_Ki, float Angle_Kd, Class_Motor_C620 &motor);

void Set_GM6020_Omega_PID_Parameters(float Omega_Kp, float Omega_Ki, float Omega_Kd, float Omega_Kf, Class_Motor_GM6020 &motor2);

void Set_M2006_Omega_PID_Parameters(float Omega_Kp, float Omega_Ki, float Omega_Kd, float Omega_Kf, Class_Motor_C610 &motor3 , Class_Motor_C610 &motor4);

void Set_M2006_Angle_PID_Parameters(float Omega_Kp, float Omega_Ki, float Omega_Kd, float Omega_Kf, Class_Motor_C610 &motor3 , Class_Motor_C610 &motor4);


//机器人各项参数控制
void Move_Forward_Speed_Control(float Robot_Target_Speed , float Wheel_Omega_Ratio , float Wheel_Radius ,Class_Motor_C620 &motor);

void Robot_Move_Distance_Control(float Robot_Target_Distance, float Wheel_Omega_Ratio, float Wheel_Radius, Class_Motor_C620 &motor);

void Rotate_Distance_Measurement_Speed_Control(float Rotate_Target_Speed , Class_Motor_GM6020 &motor2);

void M2006_Rotate_Specified_Revolutions(float Target_Revolutions , Class_Motor_C610 &motor);  //M2006旋转指定圈数

//void Screw_Structure_Angle_Set(float Target_Angle , Class_Motor_C610 &motor); //已作废

void Motor_Stop_Operation(Motor_Name name);

void Motor_Set_Control_Method(Motor_Name name , Enum_Control_Method method); //切换控制模式 同时把目标值对齐到当前值 防止切换瞬间电机乱动

void Front_Screw_Adjust(float RPM);

void Rear_Screw_Adjust(float RPM);

void Start_Synchornize(void); //测距部分与里程数开始同步

void Stop_Synchornize(void); //测距部分与里程数停止同步

void Scan_Link_Supervision(void); //测距链路看护 放在主循环 负责真正发出START/STOP 数据断了自动重发START

uint32_t Scan_Link_Get_Restarts(void); //数据断了自动重发START的次数

uint8_t Scan_Link_Is_Wanted(void); //上位机是否要求测距

//1ms控制周期 PID+CAN+断线检测 在TIM7中断里执行
void Robot_Control_Timer_Start(void); //启动TIM7 放在电机和PID参数初始化之后

void Robot_Control_Tick_1ms(void);

//PID运算
void Forward_PID_Processing(Class_Motor_C620 &motor);

void Rotate_PID_Processing(Class_Motor_GM6020 &motor2);

void Angle_Adjusting_PID_Processing(Class_Motor_C610 &motor);

void Motor_CAN_Send_Processing(void); //四个电机PID都算完后 统一发送一次CAN控制帧


//反馈
float Get_Robot_Now_Speed(Class_Motor_C620 &motor, float Wheel_Omega_Ratio , float Wheel_Radius);

float Get_Rotate_Now_Speed(Class_Motor_GM6020 &motor2);


//回调函数配置
void CAN_Call_Back_Configuration(Struct_CAN_Rx_Buffer *Rx_Buffer , Class_Motor_C620 &motor , Class_Motor_GM6020 &motor2 , Class_Motor_C610 &motor3, Class_Motor_C610 &motor4);


#if 0 //已作废: 机械调零与管径自适应方案取消(调零 自适应 余量 角度控制 张角计算) 代码保留备查 不参与编译

//调零函数 由于结构元婴 暂时用不到
extern "C" void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin); //按钮触发回调函数

void Motor_Set_Zero(Class_Motor_C610 &motor);//调零执行函数

void Motor_Back(Class_Motor_C610 &motor);//电机回转函数

void Operate_Motor_Set_Zero(Class_Motor_C610 &motor);//调零启动函数


//自拟合函数 即和输入管径后与管壁贴合压紧 余量不能定量计算 可以通过实验拟定
void Auto_Fit_Operation(Class_Motor_C610 &motor , float Radius , float Extra);

void Structure_Init(float Radius , float Extra); //只登记请求 可以在中断里调用

void Structure_Init_Processing(void); //放在主循环 实际执行调零与卡紧


//转换与计算函数
float Angle_Round_Transfer(float Angle , Class_Motor_C610 &motor); //目标张角转换为螺母圈数

float Angle_Caculate_From_Radius(float Radius); //管道半径转换为张开角度

#endif //已作废部分结束

//void Caculate_Total_Distance(); //统计机器人走的总路程

//机器人掉线判定
void Robot_Online_Feed(void); //收到上位机Online心跳时调用

void Robot_Offline_Detection(void);

//机器人断线处理
void Handle_Robot_Offline(void);

void Robot_Back(void); //按目前的里程进行返程

void Robot_Control_Panel_Reset(void); //机器人控制面板复位

void Robot_Control_Deal_Slip(void); //机器人应对打滑问题

//时间
uint32_t Robot_Get_Time_us(void); //上电以来的微秒数 约71分钟溢出 只用来求时间差 可在中断里调用

uint64_t Robot_Get_Time_us64(void); //上电以来的微秒数 64位不溢出 可在中断里调用

#endif
