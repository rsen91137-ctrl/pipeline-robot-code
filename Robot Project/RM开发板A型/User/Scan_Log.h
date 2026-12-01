#ifndef __Scan_Log_h__
#define __Scan_Log_h__

/**
 * @file Scan_Log.h
 * @brief 测点写入SD卡 每个测点都写 不管有没有开实时建模
 *
 * 文件: 根目录 SCAN0001.CSV SCAN0002.CSV ... 每次测距(上位机StartSynchronize到StopSynchronize)一个文件
 *       编号接着卡上已有的最大编号往下排 不会覆盖旧文件
 * 内容: 第一行是表头 之后每个测点一行 用逗号隔开 Excel和Python可以直接打开
 *   seq        采样序号 不连续说明中间丢了点
 *   time_s     采样时刻 秒 主控上电起算 精确到微秒
 *   angle_deg  传感器1的转角 度 0~360 传感器2背对背安装 它的角度 = angle_deg + 180(实际夹角需标定)
 *   rho1_mm    传感器1读数 毫米 不含安装偏置 无效(超量程)时留空
 *   rho2_mm    传感器2读数 同上
 *   x_m        轴向路程 米
 *
 * 写卡方式: 测点先格式化成文本攒在内存里(4KB) 攒满了一次写进卡 每秒保存一次文件信息
 *           所以突然断电最多丢最后约1秒的数据
 * 出错处理: 没卡时每2秒试一次 写卡出错(拔卡 卡满 卡坏)时放弃当前文件 等卡恢复后开新文件继续记
 *
 * 只能在主循环里调用 写卡时会卡住几毫秒 卡内部整理时可能上百毫秒 电机控制在TIM7中断里 不受影响
 */

#include <stdint.h>
#include "Scan_Sync.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SCAN_LOG_RETRY_MS 2000U      //没卡或出错后 每隔这么久重新试一次
#define SCAN_LOG_SAVE_PERIOD_MS 1000U //每隔这么久保存一次文件信息(f_sync) 断电最多丢这么久的数据
#define SCAN_LOG_CLOSE_IDLE_MS 1000U  //上位机停止测距 且这么久没有新测点后 关闭文件 下次测距开新文件
#define SCAN_LOG_MAX_FILE_INDEX 9999U //文件编号上限 SCAN9999.CSV

typedef enum
{
    SCAN_LOG_NO_CARD = 0,   //没有卡 或卡还没准备好
    SCAN_LOG_READY = 1,     //卡已准备好 等测点来了再开文件
    SCAN_LOG_RECORDING = 2, //正在往文件里写
    SCAN_LOG_FAULT = 3      //写卡出错 下一次处理时放弃当前文件并重新准备卡
} Enum_Scan_Log_State;

typedef struct
{
    Enum_Scan_Log_State State;
    uint32_t Records_Logged;     //已交给写卡流程的测点数(在内存或已写进卡)
    uint32_t Records_Not_Logged; //因为没卡 或出错而没记下的测点数
    uint32_t Faults;             //写卡出错的次数
    uint16_t File_Index;         //当前(或最近一次)文件的编号 0表示还没开过文件
    int32_t Last_Error;          //最近一次出错时sd_storage返回的结果码 0表示没出过错
} Struct_Scan_Log_Status;

//主循环调用 每个测点都交给它 记录中时格式化后放进内存 内存满了会同步写卡
void Scan_Log_Add_Record(const Struct_Scan_Record *Record);

//主循环调用 Scan_Active为1表示上位机要求测距中 负责准备卡、定时保存、测距结束后关闭文件、出错后恢复
void Scan_Log_Process(uint8_t Scan_Active);

void Scan_Log_Get_Status(Struct_Scan_Log_Status *Status);

//把一个测点格式化成一行文本(不含换行) 返回长度 Line至少要有SCAN_LOG_LINE_MAX字节
#define SCAN_LOG_LINE_MAX 96
uint32_t Scan_Log_Format_Line(const Struct_Scan_Record *Record, char *Line);

#ifdef __cplusplus
}
#endif

#endif
