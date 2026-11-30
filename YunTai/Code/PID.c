#include "PID.h"


Pid_TypeDef x_pid;  // x
Pid_TypeDef y_pid;  // y

//float x_kp=0.012,x_ki=0.0,x_kd=0.0;

float x_kp=0.008,x_ki=0.0,x_kd=0.0;  //第二问

float y_kp=0.008 ,y_ki,y_kd;

float err,err_last,kp_m=0.012,kd_m=1;
float E=0.0,EC=0.0;


/*模糊PID可以克服普通PID无法及时调整参数的缺点*/
float Fuzzy_P(float E,float EC)
{
    /*输入量P语言值特征点*/
//    float EFF[7]={-45,-25,-15,0,15,25,45};
//    /*输入量D语言值特征点*/
//    float DFF[7]={-22.5,-12.5,-7.5,0,7.5,12.5,22.5};

    /*输入量P语言值特征点*/
    float EFF[7]={-100,-66.7,-33.3,0,33.3,66.7,100};
    /*输入量D语言值特征点*/
    float DFF[7]={-50,-33.33,-16.6,0,16.6,33.33,50};
//	float EFF[7] = {-70, -46.67, -23.33, 0, 23.33, 46.67, 70};
//float DFF[7] = {-35, -23.33, -11.67, 0, 11.67, 23.33, 35};
//	float EFF[7] = {-40, -30, -13.33, 0, 13.33, 30, 40};
//	float DFF[7] = {-20, -15, -6.67, 0, 6.67, 15, 20};
    /*输出量U语言值特征点(根据赛道类型选择不同的输出值)*/
    //float UFF[7]={ 0.6314, 0.9758, 1.3776, 1.8368, 2.3534, 2.9174, 3.6326 };
	float UFF[7];
	uint8_t i2;

	for(i2=0;i2<7;i2++)
        UFF[i2]=kp_m/6*i2;

    int rule[7][7]={
    //    0  1    2  3    4   5   6
        { 6 , 5 , 4 , 3 , 2 , 1 , 0},//0
        { 5 , 4 , 3 , 2 , 1 , 0 , 1},//1
        { 4 , 3 , 2 , 1 , 0 , 1 , 2},//2
        { 3 , 2 , 1 , 0 , 1 , 2 , 3},//3
        { 2 , 1 , 0 , 1 , 2 , 3 , 4},//4
        { 1 , 0 , 1 , 2 , 3 , 4 , 5},//5
        { 0 , 1 , 2 , 3 , 4 , 5 , 6},//6
    };

    float U=0;  /*偏差,偏差微分以及输出值的精确量*/
    float PF[2]={0},DF[2]={0},UF[4]={0};
    /*偏差,偏差微分以及输出值的隶属度*/
    int Pn=0,Dn=0,Un[4]={0};
    float t1=0,t2=0,t3=0,t4=0,temp1=0,temp2=0;
    /*隶属度的确定*/
    /*根据PD的指定语言值获得有效隶属度*/
    if(E>EFF[0] && E<EFF[6])
    {
        if(E<=EFF[1])
        {
            Pn=-2;
            PF[0]=(EFF[1]-E)/(EFF[1]-EFF[0]);
        }
        else if(E<=EFF[2])
        {
            Pn=-1;
            PF[0]=(EFF[2]-E)/(EFF[2]-EFF[1]);
        }
        else if(E<=EFF[3])
        {
            Pn=0;
            PF[0]=(EFF[3]-E)/(EFF[3]-EFF[2]);
        }
        else if(E<=EFF[4])
        {
            Pn=1;
            PF[0]=(EFF[4]-E)/(EFF[4]-EFF[3]);
        }
        else if(E<=EFF[5])
        {
            Pn=2;
            PF[0]=(EFF[5]-E)/(EFF[5]-EFF[4]);
        }
        else if(E<=EFF[6])
        {
            Pn=3;
            PF[0]=(EFF[6]-E)/(EFF[6]-EFF[5]);
        }
    }

    else if(E<=EFF[0])
    {
        Pn=-2;
        PF[0]=1;
    }
    else if(E>=EFF[6])
    {
        Pn=3;
        PF[0]=0;
    }

    PF[1]=1-PF[0];

    //判断D的隶属度
    if(EC>DFF[0]&&EC<DFF[6])
    {
        if(EC<=DFF[1])
        {
            Dn=-2;
            DF[0]=(DFF[1]-EC)/(DFF[1]-DFF[0]);
        }
        else if(EC<=DFF[2])
        {
            Dn=-1;
            DF[0]=(DFF[2]-EC)/(DFF[2]-DFF[1]);
        }
        else if(EC<=DFF[3])
        {
            Dn=0;
            DF[0]=(DFF[3]-EC)/(DFF[3]-DFF[2]);
        }
        else if(EC<=DFF[4])
        {
            Dn=1;
            DF[0]=(DFF[4]-EC)/(DFF[4]-DFF[3]);
        }
        else if(EC<=DFF[5])
        {
            Dn=2;
            DF[0]=(DFF[5]-EC)/(DFF[5]-DFF[4]);
        }
        else if(EC<=DFF[6])
        {
            Dn=3;
            DF[0]=(DFF[6]-EC)/(DFF[6]-DFF[5]);
        }
    }
    //不在给定的区间内
    else if (EC<=DFF[0])
    {
        Dn=-2;
        DF[0]=1;
    }
    else if(EC>=DFF[6])
    {
        Dn=3;
        DF[0]=0;
    }

    DF[1]=1-DF[0];

    /*使用误差范围优化后的规则表rule[7][7]*/
    /*输出值使用13个隶属函数,中心值由UFF[7]指定*/
    /*一般都是四个规则有效*/
    Un[0]=rule[Pn+2][Dn+2];
    Un[1]=rule[Pn+3][Dn+2];
    Un[2]=rule[Pn+2][Dn+3];
    Un[3]=rule[Pn+3][Dn+3];

    if(PF[0]<=DF[0])    //求小
        UF[0]=PF[0];
    else
        UF[0]=DF[0];
    if(PF[1]<=DF[0])
        UF[1]=PF[1];
    else
        UF[1]=DF[0];
    if(PF[0]<=DF[1])
        UF[2]=PF[0];
    else
        UF[2]=DF[1];
    if(PF[1]<=DF[1])
        UF[3]=PF[1];
    else
        UF[3]=DF[1];
    /*同隶属函数输出语言值求大*/
    if(Un[0]==Un[1])
    {
        if(UF[0]>UF[1])
            UF[1]=0;
        else
            UF[0]=0;
    }
    if(Un[0]==Un[2])
    {
        if(UF[0]>UF[2])
            UF[2]=0;
        else
            UF[0]=0;
    }
    if(Un[0]==Un[3])
    {
        if(UF[0]>UF[3])
            UF[3]=0;
        else
            UF[0]=0;
    }
    if(Un[1]==Un[2])
    {
        if(UF[1]>UF[2])
            UF[2]=0;
        else
            UF[1]=0;
    }
    if(Un[1]==Un[3])
    {
        if(UF[1]>UF[3])
            UF[3]=0;
        else
            UF[1]=0;
    }
    if(Un[2]==Un[3])
    {
        if(UF[2]>UF[3])
            UF[3]=0;
        else
            UF[2]=0;
    }
    t1=UF[0]*UFF[Un[0]];
    t2=UF[1]*UFF[Un[1]];
    t3=UF[2]*UFF[Un[2]];
    t4=UF[3]*UFF[Un[3]];
    temp1=t1+t2+t3+t4;
    temp2=UF[0]+UF[1]+UF[2]+UF[3];//模糊量输出
    U=temp1/temp2;
    return U;
}

float Fuzzy_D(float E,float EC)
{
    /*输入量P语言值特征点*/
    float EFF[7]={-100,-66.7,-33.3,0,33.3,66.7,100};
    /*输入量D语言值特征点*/
    float DFF[7]={-50,-33.33,-16.6,0,16.6,33.33,50};
////	float EFF[7] = {-70, -46.67, -23.33, 0, 23.33, 46.67, 70};
////float DFF[7] = {-35, -23.33, -11.67, 0, 11.67, 23.33, 35}; 
//	float EFF[7] = {-40, -30, -13.33, 0, 13.33, 30, 40};
//	float DFF[7] = {-20, -15, -6.67, 0, 6.67, 15, 20};
    /*输出量U语言值特征点(根据赛道类型选择不同的输出值)*/
    //float UFF[7]={0.35,0.55,0.89,1.32,1.67,2.39,3.14};
	float UFF[7];
    uint8_t i=0;

    for(i=0;i<7;i++)
            UFF[i]=kd_m/6*i;

    int rule[7][7]={
    //    0  1    2  3    4   5   6
        { 6 , 1 , 2 , 3 , 4 , 5 , 6},//0
        { 1 , 2 , 3 , 4 , 5 , 6 , 5},//1
        { 2 , 3 , 4 , 5 , 6 , 5 , 4},//2
        { 3 , 4 , 5 , 6 , 5 , 4 , 3},//3
        { 4 , 5 , 6 , 5 , 4 , 3 , 2},//4
        { 5 , 6 , 5 , 4 , 3 , 2 , 1},//5
        { 6 , 5 , 4 , 3 , 2 , 1 , 0},//6
    };

    float U=0;  /*偏差,偏差微分以及输出值的精确量*/
    float PF[2]={0},DF[2]={0},UF[4]={0};
    /*偏差,偏差微分以及输出值的隶属度*/
    int Pn=0,Dn=0,Un[4]={0};
    float t1=0,t2=0,t3=0,t4=0,temp1=0,temp2=0;
    /*隶属度的确定*/
    /*根据PD的指定语言值获得有效隶属度*/
    if(E>EFF[0] && E<EFF[6])
    {
        if(E<=EFF[1])
        {
            Pn=-2;
            PF[0]=(EFF[1]-E)/(EFF[1]-EFF[0]);
        }
        else if(E<=EFF[2])
        {
            Pn=-1;
            PF[0]=(EFF[2]-E)/(EFF[2]-EFF[1]);
        }
        else if(E<=EFF[3])
        {
            Pn=0;
            PF[0]=(EFF[3]-E)/(EFF[3]-EFF[2]);
        }
        else if(E<=EFF[4])
        {
            Pn=1;
            PF[0]=(EFF[4]-E)/(EFF[4]-EFF[3]);
        }
        else if(E<=EFF[5])
        {
            Pn=2;
            PF[0]=(EFF[5]-E)/(EFF[5]-EFF[4]);
        }
        else if(E<=EFF[6])
        {
            Pn=3;
            PF[0]=(EFF[6]-E)/(EFF[6]-EFF[5]);
        }
    }

    else if(E<=EFF[0])
    {
        Pn=-2;
        PF[0]=1;
    }
    else if(E>=EFF[6])
    {
        Pn=3;
        PF[0]=0;
    }

    PF[1]=1-PF[0];


    //判断D的隶属度
    if(EC>DFF[0]&&EC<DFF[6])
    {
        if(EC<=DFF[1])
        {
            Dn=-2;
            DF[0]=(DFF[1]-EC)/(DFF[1]-DFF[0]);
        }
        else if(EC<=DFF[2])
        {
            Dn=-1;
            DF[0]=(DFF[2]-EC)/(DFF[2]-DFF[1]);
        }
        else if(EC<=DFF[3])
        {
            Dn=0;
            DF[0]=(DFF[3]-EC)/(DFF[3]-DFF[2]);
        }
        else if(EC<=DFF[4])
        {
            Dn=1;
            DF[0]=(DFF[4]-EC)/(DFF[4]-DFF[3]);
        }
        else if(EC<=DFF[5])
        {
            Dn=2;
            DF[0]=(DFF[5]-EC)/(DFF[5]-DFF[4]);
        }
        else if(EC<=DFF[6])
        {
            Dn=3;
            DF[0]=(DFF[6]-EC)/(DFF[6]-DFF[5]);
        }
    }
    //不在给定的区间内
    else if (EC<=DFF[0])
    {
        Dn=-2;
        DF[0]=1;
    }
    else if(EC>=DFF[6])
    {
        Dn=3;
        DF[0]=0;
    }

    DF[1]=1-DF[0];

    /*使用误差范围优化后的规则表rule[7][7]*/
    /*输出值使用13个隶属函数,中心值由UFF[7]指定*/
    /*一般都是四个规则有效*/
    Un[0]=rule[Pn+2][Dn+2];
    Un[1]=rule[Pn+3][Dn+2];
    Un[2]=rule[Pn+2][Dn+3];
    Un[3]=rule[Pn+3][Dn+3];

    if(PF[0]<=DF[0])    //求小
        UF[0]=PF[0];
    else
        UF[0]=DF[0];
    if(PF[1]<=DF[0])
        UF[1]=PF[1];
    else
        UF[1]=DF[0];
    if(PF[0]<=DF[1])
        UF[2]=PF[0];
    else
        UF[2]=DF[1];
    if(PF[1]<=DF[1])
        UF[3]=PF[1];
    else
        UF[3]=DF[1];
    /*同隶属函数输出语言值求大*/
    if(Un[0]==Un[1])
    {
        if(UF[0]>UF[1])
            UF[1]=0;
        else
            UF[0]=0;
    }
    if(Un[0]==Un[2])
    {
        if(UF[0]>UF[2])
            UF[2]=0;
        else
            UF[0]=0;
    }
    if(Un[0]==Un[3])
    {
        if(UF[0]>UF[3])
            UF[3]=0;
        else
            UF[0]=0;
    }
    if(Un[1]==Un[2])
    {
        if(UF[1]>UF[2])
            UF[2]=0;
        else
            UF[1]=0;
    }
    if(Un[1]==Un[3])
    {
        if(UF[1]>UF[3])
            UF[3]=0;
        else
            UF[1]=0;
    }
    if(Un[2]==Un[3])
    {
        if(UF[2]>UF[3])
            UF[3]=0;
        else
            UF[2]=0;
    }
    t1=UF[0]*UFF[Un[0]];
    t2=UF[1]*UFF[Un[1]];
    t3=UF[2]*UFF[Un[2]];
    t4=UF[3]*UFF[Un[3]];
    temp1=t1+t2+t3+t4;
    temp2=UF[0]+UF[1]+UF[2]+UF[3];//模糊量输出
    U=temp1/temp2;
    return U;
}


void fuzzy_pid_x(void)
{
	err = coord.x;
	err_last = err;
    E  = err;
    EC = err - err_last;
    
    x_pid.Kp = Fuzzy_P(E,EC);
    x_pid.Kd = Fuzzy_D(E,EC);
}

void fuzzy_pid_y(void)
{
	err = coord.y;
	err_last = err;
    E  = err;
    EC = err - err_last;
    
    y_pid.Kp = Fuzzy_P(E,EC);
    y_pid.Kd = Fuzzy_D(E,EC);
}



void ALL_PID_Init(void)
{
	PID_Init(&x_pid,x_kp,x_ki,x_kd,3,-3);
	PID_Init(&y_pid,y_kp,y_ki,y_kd,3,-3);
}


/**
-- @brief     位置式PID初始化
-- @param     Pid_TypeDef *PID PID结构体
-- @param     float Kp 设定的Kp
-- @param     float Ki 设定的Ki
-- @param     float Kd 设定的Kd
-- @param     float outPutMin 限幅
-- @param     float outPutMax 限幅
**/
void PID_Init(Pid_TypeDef *PID, float Kp, float Ki, float Kd, float OutputMax, float OutputMin)
{
    PID -> Kp = Kp;
    PID -> Ki = Ki;
    PID -> Kd = Kd;
    PID_Reset(PID);
    PID -> OutputMin = OutputMin;
    PID -> OutputMax = OutputMax;
}

/* 丢失目标或反馈时清除两次采样之间的记忆，保留标定好的增益和输出范围。 */
void PID_Reset(Pid_TypeDef *PID)
{
    PID->previousError = 0.0f;
    PID->I_Out = 0.0f;
    PID->Output = 0.0f;
}

float Get_PID_Value(Pid_TypeDef *PID, float error)
{
    float change = error - PID->previousError;
    PID->previousError = error;
    /* 先按原有累计范围限幅，再计算本周期的输出。 */
    PID->I_Out += error;
    if (PID->I_Out > 3000.0f) {
        PID->I_Out = 3000.0f;
    } else if (PID->I_Out < -3000.0f) {
        PID->I_Out = -3000.0f;
    }
    PID->Output = PID->Kp * error + PID->Ki * PID->I_Out + PID->Kd * change;
    if (PID->Output > PID->OutputMax) {
        PID->Output = PID->OutputMax;
    } else if (PID->Output < PID->OutputMin) {
        PID->Output = PID->OutputMin;
    }
    return PID->Output;
}

/**
-- @brief     增量式PID初始化
-- @param     Incremental_PID_TypeDef *PID  PID结构体
-- @param     float Kp 设定的Kp
-- @param     float Ki 设定的Ki
-- @param     float Kd 设定的Kd
-- @param     float outPutMin 限幅
-- @param     float outPutMax 限幅
**/
void Incremental_PID_Init(Incremental_PID_TypeDef *PID, float Kp, float Ki, float Kd, float Out_Put_Max, float Out_Put_Min)
{
    PID -> Kp = Kp;
    PID -> Ki = Ki;
    PID -> Kd = Kd;
    PID -> Error = 0;
    PID -> Error_Last = 0;
    PID -> Error_Pre = 0;
    PID -> Output = 0.0f;
    PID -> Out_Put_Min = Out_Put_Min;
    PID -> Out_Put_Max = Out_Put_Max;
}

/**
-- @brief     增量式PID获取值
-- @param     Incremental_PID_TypeDef *PID PID结构体
-- @param     float Target_Value 目标值
-- @param     float Error 误差
-- @return    float Output 输出
**/
float Get_Incremental_PID_Value(Incremental_PID_TypeDef *PID, float Error)
{
    float P = 0.0f, I = 0.0f, D = 0.0f;
    static float Increment = 0;  // 增量

    PID -> Error = Error;  // 获取误差

    P = PID -> Error - PID -> Error_Last;  // 当前误差-上一次误差
    I = PID -> Error;
    D = PID -> Error - 2*PID->Error_Last + PID->Error_Pre;

    Increment = PID->Kp*P + PID->Ki*I + PID->Kd*D;

    PID -> Error_Pre = PID -> Error_Last;
    PID -> Error_Last = PID -> Error;

    PID -> Output = PID->Output + Increment;

    // 限幅
    if(PID -> Output > PID -> Out_Put_Max)
    {
        PID -> Output = PID -> Out_Put_Max;
    }
    else if(PID -> Output < PID -> Out_Put_Min)
    {
        PID -> Output = PID -> Out_Put_Min;
    }

    return PID -> Output;
}


