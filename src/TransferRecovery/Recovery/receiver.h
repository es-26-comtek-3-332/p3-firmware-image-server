#ifndef FR_RECEIVER_H
#define FR_RECEIVER_H
#include "main.h"
void Receiver_Init(void);
void Receiver_Poll(UART_HandleTypeDef *port);
#endif
