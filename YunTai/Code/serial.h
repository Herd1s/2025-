#ifndef __SERIAL_H
#define __SERIAL_H

#include <stdint.h>
#include "main.h"
#include "usart.h"
#include <stdio.h>
#include <String.h>

typedef struct {
    uint8_t rx_flag;
    uint8_t rx_state;
    uint8_t idx_x;
    uint8_t idx_y;
    uint8_t x_negative;  // ������X�Ƿ�Ϊ���ı�־
    uint8_t y_negative;  // ������Y�Ƿ�Ϊ���ı�־
    uint8_t data_x[3];
    uint8_t data_y[3];
} Serial_ST;

typedef struct {	
	int16_t x;
	int16_t y;
	
	uint8_t x_value;
	uint8_t y_value;
} Coord_ST;

extern unsigned char rx_data;
extern Coord_ST coord;

void Serial_Logic(void);

/* Push a single received byte into the serial parsing state.
    Can be called from UART RX callback or from USB CDC receive callback. */
void Serial_PushByte(uint8_t b);

/* Push a buffer of bytes (useful for USB bulk receives). */
void Serial_PushBuffer(uint8_t *buf, uint16_t len);

#endif
