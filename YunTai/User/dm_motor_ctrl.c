#include "dm_motor_drv.h"
#include "dm_motor_ctrl.h"
#include "string.h"
#include "stdbool.h"

motor_t motor[num];


/**
************************************************************************
* @brief:      	dm4310_motor_init: DM4310电机初始化函数
* @param:      	void
* @retval:     	void
* @details:    	初始化1个DM4310型号的电机，设置默认参数和控制模式。
*               设置ID、控制模式和命令模式等信息。
************************************************************************
**/
void dm_motor_init(void)
{
	// 初始化Motor1和Motor2的电机结构
	memset(&motor[Motor1], 0, sizeof(motor[Motor1]));
	memset(&motor[Motor2], 0, sizeof(motor[Motor2]));
//	memset(&motor[Motor3], 0, sizeof(motor[Motor3]));
//	memset(&motor[Motor4], 0, sizeof(motor[Motor4]));
//	memset(&motor[Motor5], 0, sizeof(motor[Motor5]));
//	memset(&motor[Motor6], 0, sizeof(motor[Motor6]));

    // 两轴均使用速度模式，上电时给定速度为零。
    // 设置 Motor1 的电机信息
    motor[Motor1].id = 0x01;
    motor[Motor1].mst_id = 0x11;
    motor[Motor1].tmp.read_flag = 1;
    motor[Motor1].ctrl.mode     = spd_mode;
    motor[Motor1].ctrl.vel_set  = 0.0f;
    motor[Motor1].ctrl.pos_set  = 0.0f;
    motor[Motor1].ctrl.tor_set  = 0.0f;
    motor[Motor1].ctrl.cur_set  = 0.0f;
    motor[Motor1].ctrl.kp_set   = 0.0f;        
    motor[Motor1].ctrl.kd_set   = 0.0f;
    // DM4310的 PMAX VMAX TMAX
    motor[Motor1].tmp.PMAX      = 12.5f;
    motor[Motor1].tmp.VMAX      = 30.0f;
    motor[Motor1].tmp.TMAX      = 10.0f;
	
    motor[Motor2].id = 0x02;
    motor[Motor2].mst_id = 0x12;
    motor[Motor2].tmp.read_flag = 1;
    motor[Motor2].ctrl.mode     = spd_mode;
    motor[Motor2].ctrl.vel_set  = 0.0f;
    motor[Motor2].ctrl.pos_set  = 0.0f;
    motor[Motor2].ctrl.tor_set  = 0.0f;
    motor[Motor2].ctrl.cur_set  = 0.0f;
    motor[Motor2].ctrl.kp_set   = 0.0f;        
    motor[Motor2].ctrl.kd_set   = 0.0f;
    // DM4310的 PMAX VMAX TMAX
    motor[Motor2].tmp.PMAX      = 12.5f;
    motor[Motor2].tmp.VMAX      = 30.0f;
    motor[Motor2].tmp.TMAX      = 10.0f;
	
}
/* read_flag 从 1 开始，0 表示已读完。收发共用顺序表，只接受当前请求的回复。 */
static const uint8_t register_order[] = {
    RID_UV_VALUE, RID_KT_VALUE, RID_OT_VALUE, RID_OC_VALUE, RID_ACC,
    RID_DEC, RID_MAX_SPD, RID_MST_ID, RID_ESC_ID, RID_TIMEOUT,
    RID_CMODE, RID_DAMP, RID_INERTIA, RID_HW_VER, RID_SW_VER,
    RID_SN, RID_NPP, RID_RS, RID_LS, RID_FLUX,
    RID_GR, RID_PMAX, RID_VMAX, RID_TMAX, RID_I_BW,
    RID_KP_ASR, RID_KI_ASR, RID_KP_APR, RID_KI_APR, RID_OV_VALUE,
    RID_GREF, RID_DETA, RID_V_BW, RID_IQ_CL, RID_VL_CL,
    RID_CAN_BR, RID_SUB_VER, RID_U_OFF, RID_V_OFF, RID_K1,
    RID_K2, RID_M_OFF, RID_DIR, RID_P_M, RID_X_OUT,
};

void read_all_motor_data(motor_t *motor)
{
    uint8_t step = motor->tmp.read_flag;
    if (step > 0 && step <= sizeof(register_order)) {
        read_motor_data(motor->id, register_order[step - 1]);
    }
}

void receive_motor_data(motor_t *motor, uint8_t *data)
{
    uint8_t step = motor->tmp.read_flag;
    if (step == 0 || step > sizeof(register_order) || data[2] != 0x33 ||
        data[3] != register_order[step - 1]) {
        return;
    }
    /* 电机以小端字节序回传一个 32 位参数，各寄存器的数值类型由协议决定。 */
    float_type_u value;
    memcpy(value.b_val, &data[4], sizeof(value.b_val));
    switch (data[3]) {
        case RID_UV_VALUE: motor->tmp.UV_Value = value.f_val; break;
        case RID_KT_VALUE: motor->tmp.KT_Value = value.f_val; break;
        case RID_OT_VALUE: motor->tmp.OT_Value = value.f_val; break;
        case RID_OC_VALUE: motor->tmp.OC_Value = value.f_val; break;
        case RID_ACC: motor->tmp.ACC = value.f_val; break;
        case RID_DEC: motor->tmp.DEC = value.f_val; break;
        case RID_MAX_SPD: motor->tmp.MAX_SPD = value.f_val; break;
        case RID_MST_ID: motor->tmp.MST_ID = value.u_val; break;
        case RID_ESC_ID: motor->tmp.ESC_ID = value.u_val; break;
        case RID_TIMEOUT: motor->tmp.TIMEOUT = value.u_val; break;
        case RID_CMODE: motor->tmp.cmode = value.u_val; break;
        case RID_DAMP: motor->tmp.Damp = value.f_val; break;
        case RID_INERTIA: motor->tmp.Inertia = value.f_val; break;
        case RID_HW_VER: motor->tmp.hw_ver = value.u_val; break;
        case RID_SW_VER: motor->tmp.sw_ver = value.u_val; break;
        case RID_SN: motor->tmp.SN = value.u_val; break;
        case RID_NPP: motor->tmp.NPP = value.u_val; break;
        case RID_RS: motor->tmp.Rs = value.f_val; break;
        case RID_LS: motor->tmp.Ls = value.f_val; break;
        case RID_FLUX: motor->tmp.Flux = value.f_val; break;
        case RID_GR: motor->tmp.Gr = value.f_val; break;
        case RID_PMAX: motor->tmp.PMAX = value.f_val; break;
        case RID_VMAX: motor->tmp.VMAX = value.f_val; break;
        case RID_TMAX: motor->tmp.TMAX = value.f_val; break;
        case RID_I_BW: motor->tmp.I_BW = value.f_val; break;
        case RID_KP_ASR: motor->tmp.KP_ASR = value.f_val; break;
        case RID_KI_ASR: motor->tmp.KI_ASR = value.f_val; break;
        case RID_KP_APR: motor->tmp.KP_APR = value.f_val; break;
        case RID_KI_APR: motor->tmp.KI_APR = value.f_val; break;
        case RID_OV_VALUE: motor->tmp.OV_Value = value.f_val; break;
        case RID_GREF: motor->tmp.GREF = value.f_val; break;
        case RID_DETA: motor->tmp.Deta = value.f_val; break;
        case RID_V_BW: motor->tmp.V_BW = value.f_val; break;
        case RID_IQ_CL: motor->tmp.IQ_cl = value.f_val; break;
        case RID_VL_CL: motor->tmp.VL_cl = value.f_val; break;
        case RID_CAN_BR: motor->tmp.can_br = value.u_val; break;
        case RID_SUB_VER: motor->tmp.sub_ver = value.u_val; break;
        case RID_U_OFF: motor->tmp.u_off = value.f_val; break;
        case RID_V_OFF: motor->tmp.v_off = value.f_val; break;
        case RID_K1: motor->tmp.k1 = value.f_val; break;
        case RID_K2: motor->tmp.k2 = value.f_val; break;
        case RID_M_OFF: motor->tmp.m_off = value.f_val; break;
        case RID_DIR: motor->tmp.dir = value.f_val; break;
        case RID_P_M: motor->tmp.p_m = value.f_val; break;
        case RID_X_OUT: motor->tmp.x_out = value.f_val; break;
    }
    motor->tmp.read_flag = step == sizeof(register_order) ? 0 : step + 1;
}

/* 同一个反馈 ID 承载电机参数和运动状态。寄存器回复不能作为角度限位的依据。 */
void fdcan1_rx_callback(void)
{
    uint16_t rec_id;
    uint8_t data[64];  // HAL 根据 DLC 复制数据，先接收再验证电机协议的 8 字节长度
    if (fdcanx_receive(&hfdcan1, &rec_id, data) != 8) {
        return;
    }

    motor_t *axis;
    if (rec_id == motor[Motor1].mst_id) {
        axis = &motor[Motor1];
    } else if (rec_id == motor[Motor2].mst_id) {
        axis = &motor[Motor2];
    } else {
        return;
    }
    if (data[0] == (uint8_t)axis->id && data[1] == (uint8_t)(axis->id >> 8)
        && (data[2] == 0x33 || data[2] == 0x55 || data[2] == 0xAA)) {
        receive_motor_data(axis, data);
        return;
    }
    if (axis->tmp.read_flag != 0 || (data[0] & 0x0F) != axis->id) {
        return;
    }
    dm_motor_fbdata(axis, data);
    axis->para.received_tick = HAL_GetTick();
    axis->para.feedback_valid = 1;
}
