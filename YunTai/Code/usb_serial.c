#include "usb_serial.h"

static Serial_ST serial;
Coord_ST coord;

// 内部处理单字节（保持原有状态机逻辑）
static void usb_process_byte(uint8_t rx_data)
{
    if(serial.rx_state == 0) {
        if(rx_data == (uint8_t)'(' && serial.rx_flag == 0) {
            serial.rx_state = 1;
            serial.idx_x = 0;
            serial.idx_y = 0;
            serial.x_negative = 0;
            serial.y_negative = 0;
            memset(serial.data_x, 0, sizeof(serial.data_x));
            memset(serial.data_y, 0, sizeof(serial.data_y));
        }
    } else if(serial.rx_state == 1) {
        if(rx_data == (uint8_t)',') {
            serial.rx_state = 2;
        } else {
            if(rx_data == 0x2D) { // '-'
                serial.x_negative = 1;
            } else if(rx_data >= '0' && rx_data <= '9') {
                serial.data_x[serial.idx_x ++] = rx_data - 48;
            }
        }
    } else if(serial.rx_state == 2) {
        if(rx_data == (uint8_t)')') {
            serial.rx_state = 0;
            serial.rx_flag = 1;
        } else {
            if(rx_data == 0x2D) { // '-'
                serial.y_negative = 1;
            } else if(rx_data >= '0' && rx_data <= '9') {
                serial.data_y[serial.idx_y ++] = rx_data - 48;
            }
        }
    } else {
        serial.rx_state = 0;
        memset(serial.data_x, 0, sizeof(serial.data_x));
        memset(serial.data_y, 0, sizeof(serial.data_y));
    }
}

// 由 USB 接收回调调用，buf 中包含接收到的数据（可以是多字节）
void USB_DataReceived(uint8_t *buf, uint32_t len)
{
    for(uint32_t i = 0; i < len; ++i) {
        usb_process_byte(buf[i]);
    }
}

// 保持和原来一致的解析逻辑（被定时器调用）
void Serial_Logic(void)
{
    if(serial.rx_flag) {
        if(serial.idx_x >= 3) {
            coord.x = serial.data_x[0] * 100 + serial.data_x[1] * 10 + serial.data_x[2];
        } else if(serial.idx_x >= 2) {
            coord.x = serial.data_x[0] * 10 + serial.data_x[1];
        } else if(serial.idx_x >= 1) {
            coord.x = serial.data_x[0];
        } else {
            coord.x = 0;
        }

        if(serial.idx_y >= 3) {
            coord.y = serial.data_y[0] * 100 + serial.data_y[1] * 10 + serial.data_y[2];
        } else if(serial.idx_y >= 2) {
            coord.y = serial.data_y[0] * 10 + serial.data_y[1];
        } else if(serial.idx_y >= 1) {
            coord.y = serial.data_y[0];
        } else {
            coord.y = 0;
        }
        
        if(serial.x_negative == 1) {
            coord.x = -coord.x;
        }
        if(serial.y_negative == 1) {
            coord.y = -coord.y;
        }
        serial.y_negative = 0;
        serial.x_negative = 0;
        
        serial.rx_flag = 0;
        serial.idx_x = 0;
        serial.idx_y = 0;
        memset(serial.data_x, 0, sizeof(serial.data_x));
        memset(serial.data_y, 0, sizeof(serial.data_y));
    }
}
