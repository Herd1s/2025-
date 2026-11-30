#ifndef __MYMOTOR_H__
#define __MYMOTOR_H__
#include "main.h"
#include "bsp_fdcan.h"
#include "dm_motor_ctrl.h"
#include "usb_serial.h"
#include "math.h"

extern double theta_x,theta_y;
void motor_1_limilt(void);
void motor_2_limilt(void);
void motor_1_speed_limilt(void);
void motor_2_speed_limilt(void);
extern int16_t pro_x,pro_y;
void pianyi_point(void);
extern double theta_x,theta_y;
extern int16_t x_error,y_error;
void get_x_y_error(void);


#endif

