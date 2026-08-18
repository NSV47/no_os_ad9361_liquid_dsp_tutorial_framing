#ifndef CONTROL_UART_H_
#define CONTROL_UART_H_
//------------------------------------------------
//#include "main.h"
#include <stdint.h>

#include "../../../drivers/rf-transceiver/ad9361/ad9361_api.h"

#include "xuartps.h"

void uart_control(struct ad9361_rf_phy *ad9361_phy, uint8_t *UartRecvIntrFlag, 
    uint8_t *ReceiveBuffer, uint8_t *SendBuffer, XUartPs *p_Uart, bool*);
//------------------------------------------------
#endif /* CONTROL_UART_H_ */
