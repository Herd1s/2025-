#ifndef SERIAL_H
#define SERIAL_H

#include "usb_serial.h"

/* 旧入口也交给同一个解析器，确保逐字节接收和 USB 分包的处理一致。 */
static inline void Serial_PushByte(uint8_t byte)
{
    USB_DataReceived(&byte, 1);
}

static inline void Serial_PushBuffer(uint8_t *buf, uint16_t len)
{
    USB_DataReceived(buf, len);
}

#endif
