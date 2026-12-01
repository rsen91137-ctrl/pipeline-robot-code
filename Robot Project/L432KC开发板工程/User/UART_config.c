#include "UART_config.h"

static Struct_UART_Manage_Object USART1_Manage_Stroage = {0}; //防止空指针

Struct_UART_Manage_Object *USART1_Manage_Object = &USART1_Manage_Stroage; //UART1的通讯处理结构体

int ifsend = 0;

volatile uint32_t UART1_Error_Count = 0; //接收出错后自动重启接收的次数 调试时可以在Watch窗口里看

/**
 * @brief 开启一次 DMA+空闲中断 接收 并关掉DMA半满中断
 *        不关的话 一次收到的数据超过缓冲区一半时 会先按半段回调一次 后面再按整段回调 前半段被处理两遍
 */
static void UART_Start_Receive(void){

    if(HAL_UARTEx_ReceiveToIdle_DMA(USART1_Manage_Object->UART_Handler, USART1_Manage_Object->Rx_Buffer, USART1_Manage_Object->Rx_Buffer_Length) == HAL_OK){

        __HAL_DMA_DISABLE_IT(USART1_Manage_Object->UART_Handler->hdmarx, DMA_IT_HT);

    }

}

/**
 * @brief UART初始化函数
 * 
 * @param huart 
 * @param Callback_Function 
 * @param Length 
 */

void UART_Init(UART_HandleTypeDef *huart, UART_Callback_Function Callback_Function, uint16_t Length){

    if(huart->Instance == USART1){

        USART1_Manage_Object->UART_Handler = huart;
        USART1_Manage_Object->Callback_Function = Callback_Function;
        USART1_Manage_Object->Rx_Buffer_Length = Length;
        UART_Start_Receive(); //开启UART空闲中断和DMA接收

    }

}

/**
 * @brief 中断时HAL库处理信息函数
 * 
 */

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size){

    if(huart->Instance == USART1){

        USART1_Manage_Object->Callback_Function(USART1_Manage_Object->Rx_Buffer, Size);
        UART_Start_Receive(); //重新开启UART空闲中断和DMA接收

    }

}

/**
 * @brief HAL库UART出错回调 噪声、帧错误、溢出等
 *        DMA接收时HAL遇到任何接收错误都会把接收整个停掉 然后调这个函数
 *        原来没有重写它 一次错误之后就再也收不到主控的START/STOP 只能复位
 *        经过滑环和RS422后 电刷抖动、主控那边的转换模块上电 都可能产生一个错误字节 所以在这里重新开启接收
 */

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart){

    if(huart->Instance == USART1 && USART1_Manage_Object->UART_Handler != NULL){

        UART1_Error_Count++;

        if(huart->RxState == HAL_UART_STATE_READY){

            UART_Start_Receive();

        }

    }

}

/**
 * @brief UART发送函数
 * 
 */

uint8_t UART_Send_Data(UART_HandleTypeDef *huart, uint8_t *Data, uint16_t Length)
{

    return (HAL_UART_Transmit_DMA(huart, Data, Length));

}
