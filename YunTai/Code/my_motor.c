#include "my_motor.h"

double beilv = 600.0;



void motor_1_limilt(void)
{
    if(motor[Motor1].ctrl.pos_set > 1)
    {
        motor[Motor1].ctrl.pos_set = 1;
    }
    else if(motor[Motor1].ctrl.pos_set < -1)
    {
        motor[Motor1].ctrl.pos_set = -1;
    }
}

void motor_2_limilt(void)
{
    if(motor[Motor2].ctrl.pos_set > 1)
    {
        motor[Motor2].ctrl.pos_set = 1;
    }
    else if(motor[Motor2].ctrl.pos_set < -1)
    {
        motor[Motor2].ctrl.pos_set = -1;
    }
}

/* 限位角度均为弧度。触及边界时只允许向行程内部运动。 */
void motor_1_speed_limilt(void)
{
    motor_t *axis = &motor[Motor1];
    if ((axis->para.pos >= 1.57f && axis->ctrl.vel_set > 0.0f) ||
        (axis->para.pos <= -1.57f && axis->ctrl.vel_set < 0.0f)) {
        axis->ctrl.vel_set = 0.0f;
    }
}

void motor_2_speed_limilt(void)
{
    motor_t *axis = &motor[Motor2];
    if ((axis->para.pos >= 1.2f && axis->ctrl.vel_set > 0.0f) ||
        (axis->para.pos <= -1.0f && axis->ctrl.vel_set < 0.0f)) {
        axis->ctrl.vel_set = 0.0f;
    }
}

int16_t x_error,y_error;

void get_x_y_error(void)
{
	x_error = 160 - coord.x;
	y_error = 120 - coord.y;
}

int16_t pro_x,pro_y;
void pianyi_point(void)
{
	pro_x = 160 - coord.x;
	pro_y = 120 - coord.y;
}


double theta_x,theta_y;

double get_x_deg()
{


        theta_x =  atan(pro_x/beilv);


		return theta_x;


}

double get_y_deg()
{

        theta_y =   atan(pro_y/beilv);

		return theta_y;
}



//double get_x_deg(uint16_t x)
//{
//    x_2 = x - 320.0;
//    if(x_2>=0)
//    {

//        return atan(x_2/beilv);
//    }
//    else
//    {
//        return -atan(x_2/beilv);
//    }



//}

//double get_y_deg(uint16_t y)
//{
//    y_2 = y - 240.0;
//    if(y_2>=0)
//    {

//        return atan(y_2/beilv);
//    }
//    else
//    {
//        return -atan(y_2/beilv);
//    }
//}



