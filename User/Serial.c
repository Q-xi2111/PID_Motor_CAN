#include "Serial.h"

extern DMA_HandleTypeDef hdma_usart1_tx;


//向电脑发送数据

// /*
//  *@这个函数比
// */
// void usart1_tx_dma_enable(uint8_t *data, uint16_t len)
// {

//     //disable DMA
//     //失效DMA
//     __HAL_DMA_DISABLE(&hdma_usart1_tx);
//     while(hdma_usart1_tx.Instance->CR & DMA_SxCR_EN)
//     {
//         __HAL_DMA_DISABLE(&hdma_usart1_tx);
//     }

//     //clear flag
//     //清除标志位
//     __HAL_DMA_CLEAR_FLAG(&hdma_usart1_tx, DMA_HISR_TCIF7);
//     __HAL_DMA_CLEAR_FLAG(&hdma_usart1_tx, DMA_HISR_HTIF7);

//     //set data address
//     //设置指定搬运数据的地址
//     hdma_usart1_tx.Instance->M0AR = (uint32_t)(data);
//     //set data length
//     //设置数据长度
//     hdma_usart1_tx.Instance->NDTR = len;

//     //enable DMA
//     //使能DMA
//     __HAL_DMA_ENABLE(&hdma_usart1_tx);                  //打开DMA发送功能
// }

/**
 * 实现类似printf的效果
 */
void usart_1_printf(const char *str,...){
    static uint8_t max_tx_buf[128];
    va_list ap;
    uint16_t length;
    va_start(ap,str);                           //ap不会指向字符串，而是指向str后面的可变变量，要理解函数是一个栈区
    //str中有填充位，ap会补全这些填充位，然后将填充好的字符串给max_tx_buf，然后vsprintf的返回值位max_tx_buf字符串的长度
    length=vsprintf((char*)max_tx_buf,str,ap);        
    va_end(ap);
    //从max_tx__buf中搬运数据进行发送
    HAL_UART_Transmit_DMA(&huart1,max_tx_buf,length);
}

