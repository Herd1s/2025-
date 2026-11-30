#ifndef USB_SERIAL_H
#define USB_SERIAL_H

#include <stdint.h>

typedef struct {
    int16_t x;
    int16_t y;
    uint32_t received_tick;
    uint8_t valid;  /* 1 表示有实测偏差，0 表示等待、停机或超时 */
} Coord_ST;

/* TIM3 独占这份快照。USB 中断只更新内部待领取的数据。 */
extern Coord_ST coord;

void USB_DataReceived(const uint8_t *buf, uint32_t len);
void USB_ResetReceiver(void);
void Serial_Logic(void);

#endif
