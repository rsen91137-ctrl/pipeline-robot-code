#include "Robot_test.h"

/**
 * @brief serialplot字典定义
 * 
 */

void Dictionary_Define(Class_Serialplot &serialplot){

    static char Variable_Assignment_List[][SERIALPLOT_RX_VARIABLE_ASSIGNMENT_MAX_LENGTH] = {
    //M3508电机调PID
    "po",
    "io",
    "do",
    "fo",
    "pa",
    "ia",
    "da",
    "to",
    "ta",

    //GM6020电机调PID
    "po2",
    "io2",
    "do2",
    "fo2",
    "pa2",
    "ia2",
    "da2",
    "to2",
    "ta2",

    //修改PID模式
     "3508modechange",
     "6020modechange",

     //M2006电机调PID
    "po3",
    "io3",
    "do3",
    "fo3",
    "pa3",
    "ia3",
    "da3",
    "to3",
    "ta3",

    //修改PID模式
    "M2006modechange",

    //停机
    "STOP",
    "stop3508",
    "stop6020",
    "stop2006front",
    "stop2006rear",

    //丝杆设置
    "initialize",
    "setzero",

    //串口发送控制
    "OperateSending",
    "DisableSending",

    //断连检测
    "Online",
    "FrontIncreaseForce",
    "RearIncreaseForce",

    //使能与失能L432KC测距
    "StartSynchronize",
    "StopSynchronize",

    //使能与失能实时建模 由于无线电台速率有限 开启时会关闭曲线数据传回
    "StartSynchroDataSending",
    "StopSynchroDataSending",

};

    //命令条数由数组大小自动算出 原来手写46 增删命令时容易忘改
    serialplot.Init(&huart2, sizeof(Variable_Assignment_List) / sizeof(Variable_Assignment_List[0]), (char **)Variable_Assignment_List);
    

}

/**
 * @brief serialplot回调函数配置
 * 
 * @param Buffer 串口接收数据缓存区
 * @param Length 串口接收数据长度
 * @param serialplot 串口绘图对象
 * @param motor M3508电机对象
 * @param motor2 GM6020电机对象
 * @param motor3 M2006电机对象 虽然有两个 但写一个就行
 */

void Robot_Test_Serialplot_Call_Back_Configuration(uint8_t *Buffer,
    uint16_t Length,
    Class_Serialplot &serialplot,
    Class_Motor_C620 &motor,
    Class_Motor_GM6020 &motor2,
    Class_Motor_C610 &motor3,
    float *Robot_Target_Speed,
    float *Robot_Target_Distance,
    float *Rotate_Target_Speed,
    float *Rotate_Target_Angle){

    //在本次收到的数据后面补0 解析时就不会读到上一条指令留在缓冲区里的内容
    //否则一个噪声字节盖掉旧指令的第一个字符 剩下的部分可能被当成新指令再执行一遍
    if(Length < UART_BUFFER_SIZE){

        Buffer[Length] = 0;

    }

    serialplot.UART_RxCpltCallback(Buffer);
    switch (serialplot.Get_Variable_Index())
    {
        // M3508电机调PID

        case(0):
        {
            motor.PID_Omega.Set_K_P(serialplot.Get_Variable_Value());
        }
        break;
        case(1):
        {
            motor.PID_Omega.Set_K_I(serialplot.Get_Variable_Value());
        }
        break;
        case(2):
        {
            motor.PID_Omega.Set_K_D(serialplot.Get_Variable_Value());
        }
        break;
        case(3):
        {
            motor.PID_Omega.Set_K_F(serialplot.Get_Variable_Value());
        }
        break;
        case(4):
        {
            motor.PID_Angle.Set_K_P(serialplot.Get_Variable_Value());
        }
        break;
        case(5):
        {
            motor.PID_Angle.Set_K_I(serialplot.Get_Variable_Value());
        }
        break;
        case(6):
        {
            motor.PID_Angle.Set_K_D(serialplot.Get_Variable_Value());
        }
        break;
        case(7):
        {
            // *Robot_Target_Speed = serialplot.Get_Variable_Value();
            Move_Forward_Speed_Control(serialplot.Get_Variable_Value(),MOTOR_WHEEL_OMEGA_RATIO,RADIUS,motor);
        }
        break;
        case(8):
        {
            //*Robot_Target_Distance = serialplot.Get_Variable_Value();
            Robot_Move_Distance_Control(serialplot.Get_Variable_Value(),MOTOR_WHEEL_OMEGA_RATIO,RADIUS,motor);
        }
        break;



        //GM6020电机调PID
        case(9):
        {
            motor2.PID_Omega.Set_K_P(serialplot.Get_Variable_Value());
        }
        break;
        case(10):
        {
            motor2.PID_Omega.Set_K_I(serialplot.Get_Variable_Value());
        }
        break;
        case(11):
        {
            motor2.PID_Omega.Set_K_D(serialplot.Get_Variable_Value());
        }
        break;
        case(12):
        {
            motor2.PID_Omega.Set_K_F(serialplot.Get_Variable_Value());
        }
        break;
        case(13):
        {
            motor2.PID_Angle.Set_K_P(serialplot.Get_Variable_Value());
        }
        break;
        case(14):
        {
            motor2.PID_Angle.Set_K_I(serialplot.Get_Variable_Value());
        }
        break;
        case(15):
        {
            motor2.PID_Angle.Set_K_D(serialplot.Get_Variable_Value());
        }
        break;
        case(16):
        {
            Rotate_Distance_Measurement_Speed_Control(serialplot.Get_Variable_Value() , motor2);
        }
        break;
        case(17):
        {
           //useless
        }
        break;
        case(18): // 3508modechange
        {
            if(serialplot.Get_Variable_Value() == 0){
                Motor_Set_Control_Method(M3508 , Control_Method_OMEGA);
            }
            else if(serialplot.Get_Variable_Value() == 1){
                Motor_Set_Control_Method(M3508 , Control_Method_ANGLE);
            }
        }
        break;
        case(19): // 6020modechange
        {
            if(serialplot.Get_Variable_Value() == 0){
                Motor_Set_Control_Method(GM6020 , Control_Method_OMEGA);
            }
            else if(serialplot.Get_Variable_Value() == 1){
                Motor_Set_Control_Method(GM6020 , Control_Method_ANGLE);
            }
        }
        break;
        case(20): // po3
        {
            motor3.PID_Omega.Set_K_P(serialplot.Get_Variable_Value());
        }
        break;
        case(21): // io3
        {
            motor3.PID_Omega.Set_K_I(serialplot.Get_Variable_Value());
        }
        break;
        case(22): // do3
        {
            motor3.PID_Omega.Set_K_D(serialplot.Get_Variable_Value());
        }
        break;
        case(23): // fo3
        {
            motor3.PID_Omega.Set_K_F(serialplot.Get_Variable_Value());
        }
        break;
        case(24): // pa3
        {
            motor3.PID_Angle.Set_K_P(serialplot.Get_Variable_Value());
        }
        break;
        case(25): // ia3
        {
            motor3.PID_Angle.Set_K_I(serialplot.Get_Variable_Value());
        }
        break;
        case(26): // da3
        {
            motor3.PID_Angle.Set_K_D(serialplot.Get_Variable_Value());
        }
        break;
        case(27): // to3, rad/s
        {
            motor3.Set_Target_Omega(serialplot.Get_Variable_Value() * RPM_TO_RADS);
        }
        break;
        case(28): // ta3, rad
        {
            M2006_Rotate_Specified_Revolutions(serialplot.Get_Variable_Value(), motor3);
        }
        break;
        case(29): // M2006modechange
        {
            if(serialplot.Get_Variable_Value() == 0){
                Motor_Set_Control_Method(M2006_Front , Control_Method_OMEGA);
            }
            else if(serialplot.Get_Variable_Value() == 1){
                Motor_Set_Control_Method(M2006_Front , Control_Method_ANGLE);
            }
        }
        break;
        case(30):
        {

            Motor_Stop_Operation(M3508);
            Motor_Stop_Operation(GM6020);
            Motor_Stop_Operation(M2006_Front);
            Motor_Stop_Operation(M2006_Rear);

        }
        break;
        case(31):{

            Motor_Stop_Operation(M3508);

        }
        break;
        case(32):{

            Motor_Stop_Operation(GM6020);

        }
        break;
        case(33):{

             Motor_Stop_Operation(M2006_Front);

        }
        break;
        case(34):{

            Motor_Stop_Operation(M2006_Rear);

        }
        break;
        case(35): //initialize 已作废: 机械调零与管径自适应方案取消 字典里保留这条是为了不改变后面命令的编号
        case(36): //setzero 已作废 同上
        {

            //收到也不做任何事

        }
        break;
        case(37):{

            IfPlotSending = 1;

        }
        break;
        case(38):{

             IfPlotSending = 0;

        }
        break;
        case(39):{

            Robot_Online_Feed(); //上位机每5秒发一次 刷新心跳时刻

        }
        break;
        case(40):{

            Front_Screw_Adjust(serialplot.Get_Variable_Value());

        }
        break;
        case(41):{

            Rear_Screw_Adjust(serialplot.Get_Variable_Value());

        }
        break;
        case(42):{

            Start_Synchornize(); //开始测距
            IfPlotSending = 0;

        }
        break;
        case(43):{

            Stop_Synchornize(); //停止测距

        }
        break;
        case(44):{

            IfsychroDataSending = 1; //开启实时建模
            IfPlotSending = 0;

        }
        break;
        case(45):{

            IfsychroDataSending = 0; //关闭实时建模
            IfPlotSending = 1;

        }
        break;
    }

}

/**
 * @brief 上位机链路限流 往串口2发数据前先问一下预算够不够
 *        预算按HOST_LINK_UPLINK_BUDGET_BPS每毫秒匀速补充 最多攒HOST_LINK_BURST_BYTES
 *        串口发得再快 电台也只能按透传速率往外发 不限流的话多出来的数据会堵在电台里
 *
 * @param Bytes 这次要发的字节数
 * @return 1 预算够 已经扣掉 可以发   0 预算不够 这次不发
 */

static uint8_t Host_Link_Reserve(uint16_t Bytes){

    static uint32_t Last_Tick = 0;
    static uint32_t Budget_x1000 = HOST_LINK_BURST_BYTES * 1000U; //剩余预算 单位千分之一字节 避免每毫秒补充量的小数被舍掉

    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - Last_Tick;
    uint32_t cap = HOST_LINK_BURST_BYTES * 1000U;

    Last_Tick = now;

    if(elapsed > 1000U){

        elapsed = 1000U; //防止很久没调用时乘法溢出 补满一秒的量已经足够

    }

    Budget_x1000 += elapsed * HOST_LINK_UPLINK_BUDGET_BPS;

    if(Budget_x1000 > cap){

        Budget_x1000 = cap;

    }

    if(Budget_x1000 < (uint32_t)Bytes * 1000U){

        return 0;

    }

    Budget_x1000 -= (uint32_t)Bytes * 1000U;

    return 1;

}

/**
 * @brief 开启serilaplot绘图
 *        每PLOT_PERIOD_MS发一帧 且只在上一帧发完后才填下一帧
 *        原来每个循环都重填发送缓冲区 而上一帧还在用DMA往外发 会把正在发的数据改掉
 *        还要过上位机链路限流 电台发不过来时这一帧跳过
 * 
 */

void Robot_Test_Serialplot_Plot(Class_Serialplot &serialplot , Class_Motor_C620 &motor , Class_Motor_GM6020 &motor2 , Class_Motor_C610 &motor3 , Class_Motor_C610 &motor4 , float Wheel_Omega_Ratio , float Wheel_Radius){

    static uint32_t Last_Plot_Tick = 0;

    if(IfPlotSending && !IfsychroDataSending){

    if(HAL_GetTick() - Last_Plot_Tick < PLOT_PERIOD_MS || huart2.gState != HAL_UART_STATE_READY){

        return;

    }

    Last_Plot_Tick = HAL_GetTick();

    if(!Host_Link_Reserve(PLOT_FRAME_BYTES)){

        return; //电台发不过来 这一帧跳过

    }

    float Robot_Target_Speed, Robot_Now_Speed,Rotate_Target_Speed, Rotate_Now_Speed;

    Robot_Target_Speed = motor.Get_Target_Omega() * Wheel_Radius / Wheel_Omega_Ratio;
    Rotate_Target_Speed = motor2.Get_Target_Omega() * RADS_TO_RPM;

    Robot_Now_Speed = Get_Robot_Now_Speed(motor, Wheel_Omega_Ratio , Wheel_Radius);
    Rotate_Now_Speed = Get_Rotate_Now_Speed(motor2);

    //测距链路质量(测距板 -> RS422 -> 滑环 -> 转换模块 -> 串口6) 每秒统计一次 用来判断滑环接触是否可靠
    //CH6 每秒收到的采样数 正常应接近采样率1000
    //CH7 每秒丢失的采样数 由序号跳变算出 正常应接近0
    //CH8 累计校验错误次数
    //SD卡记录 同样每秒统计一次
    //CH9  每秒写进SD卡的测点数 测距时应接近1000 为0说明没在记录
    //CH10 SD卡状态 0没卡 1卡已准备好(等测点) 2记录中 3出错(会自动恢复 开新文件)
    static uint32_t Last_Link_Tick = 0 , Last_Samples_Ok = 0 , Last_Lost_Samples = 0 , Last_Logged = 0;
    static float Link_Samples_Per_Second = 0.0f , Link_Lost_Per_Second = 0.0f , Link_Checksum_Errors = 0.0f;
    static float Log_Records_Per_Second = 0.0f , Log_State = 0.0f;

    if(HAL_GetTick() - Last_Link_Tick >= 1000U){

        Struct_Scan_Statistics Statistics;
        Struct_Scan_Log_Status Log_Status;

        Scan_Sync_Get_Statistics(&Statistics);
        Scan_Log_Get_Status(&Log_Status);

        Link_Samples_Per_Second = (float)(Statistics.Frames_Ok - Last_Samples_Ok);
        Link_Lost_Per_Second = (float)(Statistics.Lost_Samples - Last_Lost_Samples);
        Link_Checksum_Errors = (float)Statistics.Checksum_Errors;
        Log_Records_Per_Second = (float)(Log_Status.Records_Logged - Last_Logged);
        Log_State = (float)Log_Status.State;

        Last_Samples_Ok = Statistics.Frames_Ok;
        Last_Lost_Samples = Statistics.Lost_Samples;
        Last_Logged = Log_Status.Records_Logged;
        Last_Link_Tick = HAL_GetTick();

    }

    serialplot.Set_Data(10,&Robot_Target_Speed, &Robot_Now_Speed, &motor.TotalDistance , &Rotate_Target_Speed, &Rotate_Now_Speed , &Link_Samples_Per_Second , &Link_Lost_Per_Second , &Link_Checksum_Errors , &Log_Records_Per_Second , &Log_State);
    serialplot.TIM_Write_PeriodElapsedCallback();

    TIM_UART_PeriodElapsedCallback();

    }

}

/**
 * @brief CRC-16/CCITT-FALSE 多项式0x1021 初值0xFFFF 用于测点回传帧
 *        无线电台没有说明自己会不会检错 帧又长(244字节) 所以用16位校验
 */

static uint16_t Scan_Uplink_CRC16(const uint8_t *Data, uint16_t Length){

    uint16_t crc = 0xFFFFU;
    uint16_t i;
    uint8_t bit;

    for(i = 0; i < Length; i++){

        crc ^= (uint16_t)((uint16_t)Data[i] << 8);

        for(bit = 0; bit < 8U; bit++){

            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);

        }

    }

    return crc;

}

/**
 * @brief 测点处理 放在主循环 每个循环都要调用
 *        把同步模块配好的测点取出来:
 *          1. 每个测点都写SD卡 不管有没有开实时建模 (Scan_Log 文件格式见Scan_Log.h)
 *          2. 开启实时建模时 抽稀后经LR24-F无线回传上位机 只用于实时预览
 *
 *        回传帧格式(小端):
 *          字节0      帧头 0xAC
 *          字节1      本帧测点数 N (现在固定为12)
 *          之后N×20字节  每个测点 与Struct_Scan_Record相同:
 *                       序号 uint32
 *                       时间 uint32 毫秒 + uint16 不足1毫秒的微秒数(0~999)   时间(秒) = 毫秒/1000 + 微秒/1e6
 *                       角度 uint16 0~65535为一圈  角度(度) = 值 * 360 / 65536
 *                       距离1 uint16 微米 0为无效   距离2 uint16 同距离1
 *                       路程 float32 米
 *          最后2字节  CRC-16/CCITT-FALSE(多项式0x1021 初值0xFFFF) 覆盖前面所有字节 低字节在前
 *
 *        抽稀比例SCAN_UPLINK_DECIMATION按电台速率自动算 发送前还要过链路限流
 *        写SD卡时这里可能被卡住 测点在同步模块的缓冲区里排队(能存2秒) 不会丢
 * 
 */

void Robot_Test_Scan_Data_Processing(void){

    static uint8_t Pending[SCAN_UPLINK_RECORDS_PER_FRAME * sizeof(Struct_Scan_Record)]; //攒够一帧再发
    static uint8_t Pending_Count = 0;
    static uint16_t Decimation_Count = 0;

    Struct_Scan_Record Record;
    uint8_t Sending = (IfsychroDataSending && !IfPlotSending);

    //测点必须一直取走 否则缓冲区满了之后新的测点进不来
    while(Scan_Sync_Pop_Record(&Record)){

        Scan_Log_Add_Record(&Record); //每个测点都写SD卡

        if(!Sending || Pending_Count >= SCAN_UPLINK_RECORDS_PER_FRAME){

            continue; //没开回传 或上一帧还没发出去 这个点不回传(SD卡里有)

        }

        Decimation_Count++;

        if(Decimation_Count < SCAN_UPLINK_DECIMATION){

            continue;

        }

        Decimation_Count = 0;

        memcpy(&Pending[Pending_Count * sizeof(Struct_Scan_Record)], &Record, sizeof(Struct_Scan_Record));
        Pending_Count++;

    }

    if(!Sending){

        Pending_Count = 0;
        return;

    }

    if(Pending_Count >= SCAN_UPLINK_RECORDS_PER_FRAME && huart2.gState == HAL_UART_STATE_READY
       && Host_Link_Reserve(SCAN_UPLINK_FRAME_BYTES)){

        uint8_t *Tx = UART2_Manage_Object.Tx_Buffer;
        uint16_t Length = 2 + Pending_Count * sizeof(Struct_Scan_Record);
        uint16_t Crc;

        Tx[0] = SCAN_UPLINK_FRAME_HEADER;
        Tx[1] = Pending_Count;
        memcpy(&Tx[2], Pending, Pending_Count * sizeof(Struct_Scan_Record));

        Crc = Scan_Uplink_CRC16(Tx, Length);
        Tx[Length] = (uint8_t)(Crc & 0xFFU);
        Tx[Length + 1] = (uint8_t)(Crc >> 8);

        UART_Send_Data(&huart2, Tx, Length + 2);

        Pending_Count = 0;

    }

}
