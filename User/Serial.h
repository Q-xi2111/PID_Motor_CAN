#ifndef __SERIAL_H__
#define __SERIAL_H__

#include "main.h"
#include "dma.h"
#include "usart.h"
#include "gpio.h"
#include "stdio.h"
#include "stdarg.h"
#include "stdint.h"
#include "stm32f4xx_hal_dma.h"

void usart_1_printf(const char *str,...);



#endif
