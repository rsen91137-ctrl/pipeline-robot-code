#include "Scan_Log.h"
#include "sd_storage.h"

/**
 * @file Scan_Log.c
 * @brief 测点写入SD卡 文件格式和使用说明见Scan_Log.h
 *
 * 读写卡全部通过sd_storage模块 本文件不直接碰FatFs
 * 不依赖HAL头文件 只用到HAL_GetTick 方便在电脑上单独编译测试
 */

#ifdef __cplusplus
extern "C" {
#endif
uint32_t HAL_GetTick(void);
#ifdef __cplusplus
}
#endif

static const char Scan_Log_Header[] = "seq,time_s,angle_deg,rho1_mm,rho2_mm,x_m";

static Struct_Scan_Log_Status Status = {SCAN_LOG_NO_CARD, 0U, 0U, 0U, 0U, 0};
static uint32_t Last_Try_Tick = 0;     //最近一次尝试准备卡的时刻
static uint8_t Tried_Once = 0;
static uint32_t Last_Save_Tick = 0;    //最近一次保存文件信息的时刻
static uint32_t Last_Record_Tick = 0;  //最近一次收到测点的时刻
static uint16_t Next_File_Index = 0;   //下一个文件的编号 0表示还没在卡上查过

/* ---------------- 文本格式化 不用sprintf 每秒1000行也只占很少的CPU ---------------- */

/**
 * @brief 写一个无符号整数 Decimals>0时在倒数第Decimals位前加小数点 位数不够补0
 *        例: Value=12345 Decimals=3 -> "12.345"   Value=5 Decimals=3 -> "0.005"
 */
static char *Scan_Log_Put_Fixed(char *p, uint32_t Value, uint8_t Decimals)
{
    char digits[12];
    uint8_t n = 0;
    uint8_t i;

    do
    {
        digits[n++] = (char)('0' + Value % 10U);
        Value /= 10U;
    } while (Value != 0U || n <= Decimals);

    for (i = n; i > 0U; i--)
    {
        if (i == Decimals && Decimals != 0U)
        {
            *p++ = '.';
        }
        *p++ = digits[i - 1U];
    }

    return p;
}

uint32_t Scan_Log_Format_Line(const Struct_Scan_Record *Record, char *Line)
{
    char *p = Line;
    uint32_t angle_mdeg;
    float x_um_f;
    int32_t x_um;

    //序号
    p = Scan_Log_Put_Fixed(p, Record->Sequence, 0);
    *p++ = ',';

    //时间 秒 = 毫秒数.微秒 先写整秒 再写6位小数
    p = Scan_Log_Put_Fixed(p, Record->Time_ms / 1000U, 0);
    *p++ = '.';
    {
        uint32_t frac_us = (Record->Time_ms % 1000U) * 1000U + Record->Time_us;
        char *q = p + 6;
        uint8_t k;

        for (k = 0; k < 6U; k++)
        {
            *--q = (char)('0' + frac_us % 10U);
            frac_us /= 10U;
        }
        p += 6;
    }
    *p++ = ',';

    //角度 0.001度 65536对应360000毫度 即乘5625除以1024 四舍五入
    angle_mdeg = ((uint32_t)Record->Theta * 5625U + 512U) / 1024U;
    p = Scan_Log_Put_Fixed(p, angle_mdeg, 3);
    *p++ = ',';

    //两个距离 微米 -> 毫米 3位小数 无效时留空
    if (Record->Rho1_um != SCAN_RHO_INVALID)
    {
        p = Scan_Log_Put_Fixed(p, Record->Rho1_um, 3);
    }
    *p++ = ',';

    if (Record->Rho2_um != SCAN_RHO_INVALID)
    {
        p = Scan_Log_Put_Fixed(p, Record->Rho2_um, 3);
    }
    *p++ = ',';

    //路程 米 6位小数(微米) 可能为负(倒车)
    x_um_f = Record->X_m * 1000000.0f;

    if (x_um_f > 2.0e9f)
    {
        x_um_f = 2.0e9f;
    }
    else if (x_um_f < -2.0e9f)
    {
        x_um_f = -2.0e9f;
    }

    x_um = (int32_t)(x_um_f + ((x_um_f >= 0.0f) ? 0.5f : -0.5f));

    if (x_um < 0)
    {
        *p++ = '-';
        p = Scan_Log_Put_Fixed(p, (uint32_t)(-x_um), 6);
    }
    else
    {
        p = Scan_Log_Put_Fixed(p, (uint32_t)x_um, 6);
    }

    *p = '\0';

    return (uint32_t)(p - Line);
}

/* ---------------- 文件 ---------------- */

static void Scan_Log_Make_Name(uint16_t Index, char *Name)
{
    //SCANnnnn.CSV
    Name[0] = 'S'; Name[1] = 'C'; Name[2] = 'A'; Name[3] = 'N';
    Name[4] = (char)('0' + (Index / 1000U) % 10U);
    Name[5] = (char)('0' + (Index / 100U) % 10U);
    Name[6] = (char)('0' + (Index / 10U) % 10U);
    Name[7] = (char)('0' + Index % 10U);
    Name[8] = '.'; Name[9] = 'C'; Name[10] = 'S'; Name[11] = 'V'; Name[12] = '\0';
}

static void Scan_Log_Fail(SD_Card_Result Result)
{
    Status.State = SCAN_LOG_FAULT;
    Status.Faults++;
    Status.Last_Error = (int32_t)Result;
}

/**
 * @brief 卡上是否已有这个编号的文件 1有 0没有 -1出错
 *        用只读方式打开试一下 打开了就马上关掉
 */
static int8_t Scan_Log_File_Exists(uint16_t Index)
{
    char name[16];
    SD_Card_Result result;

    Scan_Log_Make_Name(Index, name);
    result = SD_Card_Open_File_To_Read_Data(name);

    if (result == SD_CARD_FILE_NOT_FOUND)
    {
        return 0;
    }

    if (result != SD_CARD_OK)
    {
        Scan_Log_Fail(result);
        return -1;
    }

    result = SD_Card_Save_And_Close_File();

    if (result != SD_CARD_OK)
    {
        Scan_Log_Fail(result);
        return -1;
    }

    return 1;
}

/**
 * @brief 找卡上已有的最大编号 用二分法 只要试十几次 不用一个个试
 *        假设编号是从1开始连续的 中间删掉过文件也没关系: 开新文件时遇到重名会自动往后挪
 * @return 下一个可用的编号 出错返回0
 */
static uint16_t Scan_Log_Find_Next_Index(void)
{
    uint16_t low = 0; //已知存在(0表示一个都没有)
    uint16_t high = SCAN_LOG_MAX_FILE_INDEX + 1U; //已知不存在

    while ((uint16_t)(high - low) > 1U)
    {
        uint16_t mid = (uint16_t)((low + high) / 2U);
        int8_t exists = Scan_Log_File_Exists(mid);

        if (exists < 0)
        {
            return 0;
        }

        if (exists)
        {
            low = mid;
        }
        else
        {
            high = mid;
        }
    }

    return (uint16_t)(low + 1U);
}

/**
 * @brief 开一个新文件并写表头 成功后进入记录状态
 */
static void Scan_Log_Open_New_File(void)
{
    char name[16];
    SD_Card_Result result;

    if (Next_File_Index == 0U)
    {
        Next_File_Index = Scan_Log_Find_Next_Index();

        if (Next_File_Index == 0U)
        {
            return; //查找时出错 已进入故障状态
        }
    }

    while (Next_File_Index <= SCAN_LOG_MAX_FILE_INDEX)
    {
        Scan_Log_Make_Name(Next_File_Index, name);
        result = SD_Card_Create_New_File(name);

        if (result == SD_CARD_FILE_ALREADY_EXISTS)
        {
            Next_File_Index++; //重名 往后挪 不覆盖旧文件
            continue;
        }

        if (result != SD_CARD_OK)
        {
            Scan_Log_Fail(result);
            return;
        }

        Status.File_Index = Next_File_Index;
        Next_File_Index++;

        result = SD_Card_Add_One_Line_To_Memory(Scan_Log_Header);

        if (result != SD_CARD_OK)
        {
            Scan_Log_Fail(result);
            return;
        }

        Status.State = SCAN_LOG_RECORDING;
        Last_Save_Tick = HAL_GetTick();
        return;
    }

    Scan_Log_Fail(SD_CARD_DATA_TOO_LARGE); //编号用完了 卡上已有9999个文件
}

/* ---------------- 对外接口 ---------------- */

void Scan_Log_Add_Record(const Struct_Scan_Record *Record)
{
    char line[SCAN_LOG_LINE_MAX];
    SD_Card_Result result;

    Last_Record_Tick = HAL_GetTick();

    if (Status.State == SCAN_LOG_READY)
    {
        Scan_Log_Open_New_File(); //测点来了才开文件 这样每次测距一个文件
    }

    if (Status.State != SCAN_LOG_RECORDING)
    {
        Status.Records_Not_Logged++;
        return;
    }

    Scan_Log_Format_Line(Record, line);

    result = SD_Card_Add_One_Line_To_Memory(line);

    if (result == SD_CARD_MEMORY_BUFFER_FULL)
    {
        //内存攒满了 写进卡 再放这一行
        result = SD_Card_Write_Memory_Data_To_File();

        if (result == SD_CARD_OK)
        {
            result = SD_Card_Add_One_Line_To_Memory(line);
        }
    }

    if (result != SD_CARD_OK)
    {
        Scan_Log_Fail(result);
        Status.Records_Not_Logged++;
        return;
    }

    Status.Records_Logged++;
}

void Scan_Log_Process(uint8_t Scan_Active)
{
    uint32_t now = HAL_GetTick();
    SD_Card_Result result;

    switch (Status.State)
    {
    case SCAN_LOG_NO_CARD:
    {
        if (Tried_Once && now - Last_Try_Tick < SCAN_LOG_RETRY_MS)
        {
            break;
        }

        Tried_Once = 1;
        Last_Try_Tick = now;
        result = SD_Card_Prepare_For_Use();

        if (result == SD_CARD_OK)
        {
            Status.State = SCAN_LOG_READY;
            Next_File_Index = 0; //可能换过卡 重新查编号
        }
        else
        {
            Status.Last_Error = (int32_t)result; //没卡 不算故障 过一会再试
        }

        break;
    }

    case SCAN_LOG_READY:
    {
        break; //等测点来了在Scan_Log_Add_Record里开文件
    }

    case SCAN_LOG_RECORDING:
    {
        //上位机已经停止测距 并且一段时间没有新测点了: 这次测距结束 保存并关闭文件
        if (!Scan_Active && now - Last_Record_Tick >= SCAN_LOG_CLOSE_IDLE_MS)
        {
            result = SD_Card_Save_And_Close_File();

            if (result != SD_CARD_OK)
            {
                Scan_Log_Fail(result);
                break;
            }

            Status.State = SCAN_LOG_READY;
            break;
        }

        //定时保存 把内存里的数据写进卡并更新文件长度 断电时最多丢这一段
        if (now - Last_Save_Tick >= SCAN_LOG_SAVE_PERIOD_MS)
        {
            Last_Save_Tick = now;
            result = SD_Card_Save_All_Data_To_Card();

            if (result != SD_CARD_OK)
            {
                Scan_Log_Fail(result);
            }
        }

        break;
    }

    case SCAN_LOG_FAULT:
    default:
    {
        //放弃当前文件(已经保存过的部分还在卡上) 回到没卡状态
        //下一次处理时立刻重新准备卡: 偶尔一次写卡出错时马上开新文件接着记 少丢点
        //卡真的拔了或坏了的话 准备会失败 之后每SCAN_LOG_RETRY_MS再试
        SD_Card_Give_Up_Unsaved_Data_And_Reset();
        Status.State = SCAN_LOG_NO_CARD;
        Tried_Once = 0;
        break;
    }
    }
}

void Scan_Log_Get_Status(Struct_Scan_Log_Status *Status_Out)
{
    *Status_Out = Status;
}
