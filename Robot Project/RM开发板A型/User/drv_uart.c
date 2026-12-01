/**
 * @file drv_uart.c
 * @author yssickjgd (1345578933@qq.com)
 * @brief 仿照SCUT-Robotlab改写的UART通信初始化与配置流程
 * @version 0.1
 * @date 2022-08-05
 *
 * @copyright USTC-RoboWalker (c) 2022
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "drv_uart.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

Struct_UART_Manage_Object UART1_Manage_Object = {0};
Struct_UART_Manage_Object UART2_Manage_Object = {0};
Struct_UART_Manage_Object UART3_Manage_Object = {0};
Struct_UART_Manage_Object UART4_Manage_Object = {0};
Struct_UART_Manage_Object UART5_Manage_Object = {0};
Struct_UART_Manage_Object UART6_Manage_Object = {0};
Struct_UART_Manage_Object UART7_Manage_Object = {0};
Struct_UART_Manage_Object UART8_Manage_Object = {0};

/* Private function declarations ---------------------------------------------*/

/**
 * @brief 开启一次 DMA+空闲中断 接收
 *        关掉DMA的半满中断: 否则一次收到的数据超过缓冲区一半时 会先按半段回调一次 后面再按整段回调 前半段被处理两遍
 *
 * @param Object 对应串口的处理结构体
 */
static void UART_Start_Receive(Struct_UART_Manage_Object *Object)
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(Object->UART_Handler, Object->Rx_Buffer, Object->Rx_Buffer_Length) == HAL_OK)
    {
        __HAL_DMA_DISABLE_IT(Object->UART_Handler->hdmarx, DMA_IT_HT);
    }
}

/**
 * @brief 由串口句柄找到对应的处理结构体
 */
static Struct_UART_Manage_Object *UART_Get_Manage_Object(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) return &UART1_Manage_Object;
    if (huart->Instance == USART2) return &UART2_Manage_Object;
    if (huart->Instance == USART3) return &UART3_Manage_Object;
    if (huart->Instance == UART4) return &UART4_Manage_Object;
    if (huart->Instance == UART5) return &UART5_Manage_Object;
    if (huart->Instance == USART6) return &UART6_Manage_Object;
    if (huart->Instance == UART7) return &UART7_Manage_Object;
    if (huart->Instance == UART8) return &UART8_Manage_Object;
    return NULL;
}

/* function prototypes -------------------------------------------------------*/

/**
 * @brief 初始化UART
 *
 * @param huart UART编号
 * @param Callback_Function 处理回调函数
 */
void UART_Init(UART_HandleTypeDef *huart, UART_Call_Back Callback_Function, uint16_t Rx_Buffer_Length)
{
    if (huart->Instance == USART1)
    {
        UART1_Manage_Object.UART_Handler = huart;
        UART1_Manage_Object.Callback_Function = Callback_Function;
        UART1_Manage_Object.Rx_Buffer_Length = Rx_Buffer_Length;
        UART_Start_Receive(&UART1_Manage_Object);
    }
    else if (huart->Instance == USART2)
    {
        UART2_Manage_Object.UART_Handler = huart;
        UART2_Manage_Object.Callback_Function = Callback_Function;
        UART2_Manage_Object.Rx_Buffer_Length = Rx_Buffer_Length;
        UART_Start_Receive(&UART2_Manage_Object);
    }
    else if (huart->Instance == USART3)
    {
        UART3_Manage_Object.UART_Handler = huart;
        UART3_Manage_Object.Callback_Function = Callback_Function;
        UART3_Manage_Object.Rx_Buffer_Length = Rx_Buffer_Length;
        UART_Start_Receive(&UART3_Manage_Object);
    }
    else if (huart->Instance == UART4)
    {
        UART4_Manage_Object.UART_Handler = huart;
        UART4_Manage_Object.Callback_Function = Callback_Function;
        UART4_Manage_Object.Rx_Buffer_Length = Rx_Buffer_Length;
        UART_Start_Receive(&UART4_Manage_Object);
    }
    else if (huart->Instance == UART5)
    {
        UART5_Manage_Object.UART_Handler = huart;
        UART5_Manage_Object.Callback_Function = Callback_Function;
        UART5_Manage_Object.Rx_Buffer_Length = Rx_Buffer_Length;
        UART_Start_Receive(&UART5_Manage_Object);
    }
    else if (huart->Instance == USART6)
    {
        UART6_Manage_Object.UART_Handler = huart;
        UART6_Manage_Object.Callback_Function = Callback_Function;
        UART6_Manage_Object.Rx_Buffer_Length = Rx_Buffer_Length;
        UART_Start_Receive(&UART6_Manage_Object);
    }
    else if (huart->Instance == UART7)
    {
        UART7_Manage_Object.UART_Handler = huart;
        UART7_Manage_Object.Callback_Function = Callback_Function;
        UART7_Manage_Object.Rx_Buffer_Length = Rx_Buffer_Length;
        UART_Start_Receive(&UART7_Manage_Object);
    }
    else if (huart->Instance == UART8)
    {
        UART8_Manage_Object.UART_Handler = huart;
        UART8_Manage_Object.Callback_Function = Callback_Function;
        UART8_Manage_Object.Rx_Buffer_Length = Rx_Buffer_Length;
        UART_Start_Receive(&UART8_Manage_Object);
    }
}

/**
 * @brief 发送数据帧
 *
 * @param huart UART编号
 * @param Data 被发送的数据指针
 * @param Length 长度
 * @return uint8_t 执行状态
 */
uint8_t UART_Send_Data(UART_HandleTypeDef *huart, uint8_t *Data, uint16_t Length)
{
    return (HAL_UART_Transmit_DMA(huart, Data, Length));
}

/**
 * @brief UART的TIM定时器中断发送回调函数
 *
 */
void TIM_UART_PeriodElapsedCallback()
{
    // UART2串口绘图
    UART_Send_Data(&huart2, UART2_Manage_Object.Tx_Buffer, 1 + 12 * sizeof(float));
}

/**
 * @brief HAL库UART接收DMA空闲中断
 *
 * @param huart UART编号
 * @param Size 长度
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    //选择回调函数
    if (huart->Instance == USART1)
    {
        UART1_Manage_Object.Callback_Function(UART1_Manage_Object.Rx_Buffer, Size);
        UART_Start_Receive(&UART1_Manage_Object);
    }
    else if (huart->Instance == USART2)
    {
        UART2_Manage_Object.Callback_Function(UART2_Manage_Object.Rx_Buffer, Size);
        UART_Start_Receive(&UART2_Manage_Object);
    }
    else if (huart->Instance == USART3)
    {
        UART3_Manage_Object.Callback_Function(UART3_Manage_Object.Rx_Buffer, Size);
        UART_Start_Receive(&UART3_Manage_Object);
    }
    else if (huart->Instance == UART4)
    {
        UART4_Manage_Object.Callback_Function(UART4_Manage_Object.Rx_Buffer, Size);
        UART_Start_Receive(&UART4_Manage_Object);
    }
    else if (huart->Instance == UART5)
    {
        UART5_Manage_Object.Callback_Function(UART5_Manage_Object.Rx_Buffer, Size);
        UART_Start_Receive(&UART5_Manage_Object);
    }
    else if (huart->Instance == USART6)
    {
        UART6_Manage_Object.Callback_Function(UART6_Manage_Object.Rx_Buffer, Size);
        UART_Start_Receive(&UART6_Manage_Object);
    }
    else if (huart->Instance == UART7)
    {
        UART7_Manage_Object.Callback_Function(UART7_Manage_Object.Rx_Buffer, Size);
        UART_Start_Receive(&UART7_Manage_Object);
    }
    else if (huart->Instance == UART8)
    {
        UART8_Manage_Object.Callback_Function(UART8_Manage_Object.Rx_Buffer, Size);
        UART_Start_Receive(&UART8_Manage_Object);
    }
}

/**
 * @brief HAL库UART出错回调 噪声、帧错误、溢出等
 *        DMA接收时HAL遇到任何接收错误都会把接收整个停掉 然后调这个函数
 *        原来没有重写它 一次错误之后这个串口就再也收不到数据了 只能复位
 *        测距数据经过滑环和RS422转换模块 电刷抖动、模块上电都可能产生一个错误字节 所以必须在这里重新开启接收
 *
 * @param huart UART编号
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    Struct_UART_Manage_Object *Object = UART_Get_Manage_Object(huart);

    if (Object == NULL || Object->UART_Handler == NULL || Object->Callback_Function == NULL)
    {
        return; //这个串口没有用UART_Init开启接收
    }

    Object->Error_Count++;

    if (huart->RxState == HAL_UART_STATE_READY)
    {
        UART_Start_Receive(Object);
    }
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
