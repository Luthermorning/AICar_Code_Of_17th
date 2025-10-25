#include "YJX.h"

/**************************************************************************/
//————————————————参数变量————————————————
//裁判系统
uint8 msg[18] = { 0 };
//路径规划
int16 locationcount = 0;
float visited[AMOUNT][1][3] = { 0 }; //该三维矩阵中 0放置标志位 1为x轴 2为y轴
float distance[AMOUNT] = { 0 };
// float angle[AMOUNT] = { 0 };
float targetdistance = 0;
float targetangle = 0;
float photoStopgo = 0;
planPIDPara PlanXpara;
planPIDPara PlanYpara;
extern uint16 Flag_F;
int16 planCount = 0;
// PS2手柄
uint16 Handkey;
uint8 Comd[2] = { 0x01, 0x42 }; //???????????????
uint8 Data[9] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }; //??????????
uint16 MASK[] = {
    PSB_SELECT,
    PSB_L3,
    PSB_R3,
    PSB_START,
    PSB_PAD_UP,
    PSB_PAD_RIGHT,
    PSB_PAD_DOWN,
    PSB_PAD_LEFT,
    PSB_L2,
    PSB_R2,
    PSB_L1,
    PSB_R1,
    PSB_GREEN,
    PSB_RED,
    PSB_BLUE,
    PSB_PINK
}; //???????????

int count = 0;
float Vtyy = 0;
float Vtxx = 0;
//蓝牙UART
uint8 example_rx_buffer;
lpuart_transfer_t example_receivexfer;
lpuart_handle_t example_g_lpuartHandle;
uint8 uart_data;
uint8 uart_send;
uint8 uart1_databuffer[16];
uint8 uart1_index = 0;
/////////////////////////////uart4////////////////////////////////
uint8 example_rx_buffer4;
lpuart_transfer_t example_receivexfer4;
lpuart_handle_t example_g_lpuartHandle4;
uint8 uart4_databuffer[8];
uint8 uart4_index = 0;
///////////////////////////////////////////////////
int8 position_delta[2];
// char speedLf[10];
// char speedRf[10];
// char speedLb[10];
// char speedRb[10];

//惯导解算
//位置结构体
INS2DPara INS_para;
extern int8 PlaceFlag; //位置偏差标志位
PlaceBiasPara plpara;
placebiasPIDPara Bparax;
placebiasPIDPara Bparay;

//惯性导航变量
GyroPara GyroOffset;
AccPara AccOffset;
ICMdara icm_data; //处理后的六轴数据
extern int16 icm_gyro_x, icm_gyro_y, icm_gyro_z; // ICM20602采集的六轴数值
extern int16 icm_acc_x, icm_acc_y, icm_acc_z;

//三阶kalman滤波做导航位置
float yaw_kalman;
float Q_angle = 0.001;
float Q_gyro = 0.003;
float R_angle = 0.5;
float dt = 0.01; // dt为1ms
char C_0 = 1;
float Q_bias = 0, Angle_err;
float PCt_0, PCt_1, E;
float K_0, K_1, t_0, t_1;
float Pdot[4] = { 0, 0, 0, 0 };
float PP[2][2] = { { 1, 0 }, { 0, 1 } };

//互补滤波算法 并计算出相应的变换角
Eulerpara euler_para; //欧拉角
float I_ex, I_ey, I_ez; // 误差积分
Quaterpara Q_info = { 1, 0, 0, 0 }; // 四元数初始化
float icm_kp = 0.17; // 加速度计的收敛速率比例增益
float icm_ki = 0.004; // 陀螺仪收敛速率的积分增益

// systick定时中断的标志位
extern volatile uint32_t g_eventTimeMilliseconds;
unsigned char Pro2msFlag = 0;

//麦克纳姆轮速度解算
GetV getv;
float a = 0.2; //车的x轴方向半长
float b = 0.4; //车的y轴方向半长
uint8 classification;
//速度环PID
PIDpara Ppara1;
PIDpara Ppara2;
PIDpara Ppara3;
PIDpara Ppara4;

//角度环参量
float beita = 0.2;
anglePIDPara Apara;
float Anglewant = 0;
extern int16 expect_speed;
extern double expect_angle;
extern int16 expect_w;
extern float expect_stopgo;

//速度环参量
speedPIDPara Spara1;
speedPIDPara Spara2;
speedPIDPara Spara3;
speedPIDPara Spara4;
int16 speedWant1 = 0;
int16 speedWant2 = 0;
int16 speedWant3 = 0;
int16 speedWant4 = 0;

//编码器传值
uint16 ECPULSE1 = 0;
uint16 ECPULSE2 = 0;
uint16 ECPULSE3 = 0;
uint16 ECPULSE4 = 0;

//电机占空比
int32 motor1;
int32 motor2;
int32 motor3;
int32 motor4;

float uart4_count = 0;
/****************************湮鲸虾队函数***********************************/
/**************************************************************************/
int16 out_flag = 1;
float XVoutgo, YVoutgo, XXoutgo, YXoutgo;
float XVbackgo, YVbackgo, XXbackgo, YXbackgo;
//入库
void BackGarage(void)
{
    XXbackgo = coordinateTransformationX(1) - INS_para.all_X;
    YXbackgo = coordinateTransformationY(1) - INS_para.all_Y;

    XVbackgo = planPID(&PlanXpara, XXbackgo, INS_para.Now_X);
    YVbackgo = planPID(&PlanYpara, YXbackgo, INS_para.Now_Y);
    speedWant1 = -(int16)(YVbackgo + XVbackgo + expect_w * (a + b));
    speedWant2 = -(int16)(YVbackgo - XVbackgo + expect_w * (a + b));
    speedWant3 = (int16)(YVbackgo - XVbackgo - expect_w * (a + b));
    speedWant4 = (int16)(YVbackgo + XVbackgo - expect_w * (a + b));

    if ((fabs(INS_para.Now_X) > fabs(XXbackgo)) && (fabs(INS_para.Now_Y) > fabs(YXbackgo))) {
        speedWant1 = -(int16)(expect_w * (a + b)); //停车
        speedWant2 = -(int16)(expect_w * (a + b));
        speedWant3 = (int16)(expect_w * (a + b));
        speedWant4 = (int16)(expect_w * (a + b));
    }
}

//出库
void OutGarage(void)
{
    XXoutgo = 15;
    YXoutgo = 0;

    XVoutgo = planPID(&PlanXpara, XXoutgo, INS_para.Now_X);
    YVoutgo = planPID(&PlanYpara, YXoutgo, INS_para.Now_Y);
    speedWant1 = -(int16)(YVoutgo + XVoutgo + expect_w * (a + b));
    speedWant2 = -(int16)(YVoutgo - XVoutgo + expect_w * (a + b));
    speedWant3 = (int16)(YVoutgo - XVoutgo - expect_w * (a + b));
    speedWant4 = (int16)(YVoutgo + XVoutgo - expect_w * (a + b));

    if ((fabs(INS_para.Now_X) > fabs(XXoutgo))) {
        // if ((XVoutgo > -1) && (XVoutgo < 1)) {
        speedWant1 = -(int16)(expect_w * (a + b)); //停车
        speedWant2 = -(int16)(expect_w * (a + b));
        speedWant3 = (int16)(-expect_w * (a + b));
        speedWant4 = (int16)(-expect_w * (a + b));

        INS_para.Now_X = 0;
        INS_para.Now_Y = 0;
        INS_para.all_X = 0;
        INS_para.all_Y = 0;

        systick_delay_ms(1000);

        out_flag = 0;
        // }
    }
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      智能视觉组数据转发模块 发送函数
//  @param      uartn               串口枚举
//  @param      second              运行时长（秒）
//  @param      msecond             运行时长（毫秒）
//  @param      pos_x               X坐标
//  @param      pos_y               Y坐标
//  @param      cg                  类别
//  Sample usage:
//-------------------------------------------------------------------------------------------------------------------
void send_msg(UARTN_enum uartn, uint16 second, uint16 msecond, uint8 pos_x, uint8 pos_y, category_enum cg)
{
    //时间信息
    msg[0] = second / 100 + '0';
    msg[1] = second % 100 / 10 + '0';
    msg[2] = second % 10 + '0';
    msg[3] = '.';
    msg[4] = msecond / 100 + '0';
    msg[5] = msecond % 100 / 10 + '0';
    msg[6] = msecond % 10 + '0';

    //坐标X信息
    msg[7] = ' ';
    msg[8] = pos_x / 10 + '0';
    msg[9] = pos_x % 10 + '0';

    //坐标Y信息
    msg[10] = ' ';
    msg[11] = pos_y / 10 + '0';
    msg[12] = pos_y % 10 + '0';

    //类别 大类信息
    msg[13] = ' ';
    msg[14] = (uint8)cg / 6 + '0';

    //类别 小类信息
    msg[15] = ' ';
    msg[16] = (uint8)cg % 6 + '0';

    msg[17] = '\n';
    uart_putbuff(uartn, msg, 18);
}

//————————————————总体状态设置（控制台）——————————————
int16 photokey = 0;
int16 distinguishFlag = 0; // 0为未识别 1为识别结束 需要识别结束的时候向车载1064发标志位
int16 carryFlag = 2; // 0为未搬运 1为正在搬运 2为上一次搬运结束
int16 holdFlag = 0; // 0表示未抓取 1表示已吸附

//测试用
void text_Init(void)
{
    visited[0][0][0] = 1;
    visited[0][0][1] = coordinateTransformationX(17);
    visited[0][0][2] = coordinateTransformationY(17);

    visited[1][0][0] = 1;
    visited[1][0][1] = coordinateTransformationX(15);
    visited[1][0][2] = coordinateTransformationY(22);

    visited[2][0][0] = 1;
    visited[2][0][1] = coordinateTransformationX(4);
    visited[2][0][2] = coordinateTransformationY(6);

    visited[3][0][0] = 1;
    visited[3][0][1] = coordinateTransformationX(14);
    visited[3][0][2] = coordinateTransformationY(6);

    visited[4][0][0] = 1;
    visited[4][0][1] = coordinateTransformationX(6);
    visited[4][0][2] = coordinateTransformationY(11);

    visited[5][0][0] = 1;
    visited[5][0][1] = coordinateTransformationX(12);
    visited[5][0][2] = coordinateTransformationY(21);

    visited[6][0][0] = 1;
    visited[6][0][1] = coordinateTransformationX(5);
    visited[6][0][2] = coordinateTransformationY(5);

    visited[7][0][0] = 1;
    visited[7][0][1] = coordinateTransformationX(2);
    visited[7][0][2] = coordinateTransformationY(21);

    visited[8][0][0] = 1;
    visited[8][0][1] = coordinateTransformationX(2);
    visited[8][0][2] = coordinateTransformationY(13);

    visited[9][0][0] = 1;
    visited[9][0][1] = coordinateTransformationX(12);
    visited[9][0][2] = coordinateTransformationY(13);

    visited[10][0][0] = 1;
    visited[10][0][1] = coordinateTransformationX(9);
    visited[10][0][2] = coordinateTransformationY(16);

    visited[11][0][0] = 1;
    visited[11][0][1] = coordinateTransformationX(6);
    visited[11][0][2] = coordinateTransformationY(19);

    // visited[13][0][0] = 1;
    // visited[13][0][1] = 0;
    // visited[13][0][2] = 140;
}

float coordinateTransformationX(int16 targetPiont)
{
    float realDistance;
    realDistance = (targetPiont)*20 * (1.0 / 4.0);

    return realDistance;
}

float coordinateTransformationY(int16 targetPiont)
{
    float realDistance;
    // if (targetPiont <= 10)
    realDistance = (targetPiont)*20 * 0.2697 + 1.516;
    // else
    // realDistance = (targetPiont)*20 * (1.0 / 3.65);

    return realDistance;
}

float nibianhuanzuobiaoX(float zhi)
{
    float xbianhuan;
    xbianhuan = zhi * 4 / 20;

    return xbianhuan;
}

float nibianhuanzuobiaoY(float zhi)
{
    float xbianhuan;
    // if (zhi < 61.5)
    xbianhuan = (zhi - 1.516) / 0.2697 / 20;
    // else
    //     xbianhuan = zhi * 3.65 / 20;

    return xbianhuan;
}

float XVgo = 0;
float YVgo = 0;
float XXstopgo = 0;
float YXstopgo = 0;
int carryi;
int16 carryover = 0; //搬运时候目标值只算一次的标志位 0为还没算 1为已经算过
float carrystopgo = 0;
float planover[3] = { 0 };
int areaFlag = 0;
void planover_Init(void)
{
    planover[0] = coordinateTransformationY(0); //区域1
    planover[1] = coordinateTransformationX(22); //区域2
    planover[2] = coordinateTransformationY(26); //区域3
}

//调试用两轴速度
// int vvvvvx, vvvvvy;
void control(void)
{
    if (carryFlag == 2) {
        speedWant1 = -(int16)(expect_w * (a + b));
        speedWant2 = -(int16)(expect_w * (a + b));
        speedWant3 = (int16)(-expect_w * (a + b));
        speedWant4 = (int16)(-expect_w * (a + b));
        plan_Init();
        // BeepRing(1);
        if (photokey >= 0) {
            carryFlag = 0;
        } else {
            speedWant1 = -(int16)(expect_w * (a + b));
            speedWant2 = -(int16)(expect_w * (a + b));
            speedWant3 = (int16)(-expect_w * (a + b));
            speedWant4 = (int16)(-expect_w * (a + b));

            
            // out_flag = -1;
        }

    } else if (carryFlag == 0) {
        //此处考虑是匀速跑过去还是用PID跑过去
        // targetangle = atan(YVgo / XVgo);
        expect_angle = targetangle;
        expect_stopgo = photoStopgo;
        expect_speed = sqrt(XVgo * XVgo + YVgo * YVgo);

        // speedWant1 = -(int16)(YVgo + XVgo + expect_w * (a + b));
        // speedWant2 = -(int16)(YVgo - XVgo + expect_w * (a + b));
        // speedWant3 = (int16)(YVgo - XVgo - expect_w * (a + b));
        // speedWant4 = (int16)(YVgo + XVgo - expect_w * (a + b));
        Ctrl4Wheel(expect_speed, expect_angle, expect_w, &INS_para, expect_stopgo);
        //下面这个if是测试用
        // if ((fabs(INS_para.Now_X) > fabs(XXstopgo)) && (fabs(INS_para.Now_Y) > fabs(YXstopgo))) {
        //     carryFlag = 2;
        //     Ctrl4Wheel(0, 0, expect_w, &INS_para, 0);
        //     INS_para.Now_go = 0;
        //     INS_para.Now_X = 0;
        //     INS_para.Now_Y = 0;

        //     INS_para.all_X = visited[photokey][0][1];
        //     INS_para.all_Y = visited[photokey][0][2];
        //     systick_delay_ms(2000);
        // }
        //这之后需要在识别结束后，将carryFlag标志置1
    } else if (carryFlag == 1) {
        //搬起来
        if (holdFlag == 0) {
            speedWant1 = -(int16)(expect_w * (a + b));
            speedWant2 = -(int16)(expect_w * (a + b));
            speedWant3 = (int16)(-expect_w * (a + b));
            speedWant4 = (int16)(-expect_w * (a + b)); //先停车
            pwm_duty(PWM4_MODULE2_CHA_C30, 2500); //舵机打角 2500下去 5000是上来
            systick_delay_ms(200);
            gpio_set(B10, 1);
            systick_delay_ms(500);
            for (carryi = 2500; carryi < 6500; carryi = carryi + 100) {
                pwm_duty(PWM4_MODULE2_CHA_C30, carryi);
                systick_delay_ms(20);
            }
            holdFlag = 1;
        }
        //送过去
        // 0-4水果 5-9交通工具 10-14动物
        //区域1动物 区域2交通工具 区域3水果
        if (carryover == 0) {
            if ((classification >= 0) && (classification < 5)) {
                areaFlag = 2;
                YXstopgo = planover[areaFlag] - INS_para.all_Y;
                // if (YXstopgo > 70)
                //     YXstopgo += (YXstopgo - 70) / 50 * (20 * 0.2697 + 1.516);
                // else if (YXstopgo < 70)
                //     YXstopgo -= (-YXstopgo - 70) / 50 * (20 * 0.2697 + 1.516);
                XXstopgo = 0;
                carryover = 1;
            } else if ((classification >= 5) && (classification < 10)) {
                areaFlag = 1;
                YXstopgo = 0;
                XXstopgo = planover[areaFlag] - INS_para.all_X;
                carryover = 1;
            } else if ((classification >= 10) && (classification < 15)) {
                areaFlag = 0;
                XXstopgo = 0;
                YXstopgo = planover[areaFlag] - INS_para.all_Y;
                // if (YXstopgo > 70)
                //     YXstopgo += (YXstopgo - 70) / 50 * (20 * 0.2697 + 1.516);
                // else if (YXstopgo < 70)
                //     YXstopgo -= (-YXstopgo - 70) / 50 * (20 * 0.2697 + 1.516);
                carryover = 1;
            }
        }

        if (PlaceFlag == 1) {
            carrystopgo = sqrt(YXstopgo * YXstopgo + XXstopgo * XXstopgo);
            //XVgo = planPID(&PlanXpara, XXstopgo, INS_para.Now_X);
            //YVgo = planPID(&PlanYpara, YXstopgo, INS_para.Now_Y);
            speedWant1 = -(int16)(YVgo + XVgo + expect_w * (a + b));
            speedWant2 = -(int16)(YVgo - XVgo + expect_w * (a + b));
            speedWant3 = (int16)(YVgo - XVgo - expect_w * (a + b));
            speedWant4 = (int16)(YVgo + XVgo - expect_w * (a + b));
        }

        //识别状态的标志位PlaceFlag
        // PlaceFlag为0时，车交给openART控制
        //其余走路径规划的过程交给车载RT1064控制
        if (PlaceFlag == 0) {
            Vtxx = beita * plpara.Xout;
            Vtyy = -beita * plpara.Yout;
            speedWant1 = -(int16)(Vtyy + Vtxx + expect_w * (a + b));
            speedWant2 = -(int16)(Vtyy - Vtxx + expect_w * (a + b));
            speedWant3 = (int16)(Vtyy - Vtxx - expect_w * (a + b));
            speedWant4 = (int16)(Vtyy + Vtxx - expect_w * (a + b));
        }

        if (PlaceFlag == 8) {
            speedWant1 = -(int16)(expect_w * (a + b));
            speedWant2 = -(int16)(expect_w * (a + b));
            speedWant3 = (int16)(-expect_w * (a + b));
            speedWant4 = (int16)(-expect_w * (a + b)); //先停车

            if (areaFlag == 0) {
                INS_para.all_X = visited[photokey][0][1];
                INS_para.all_Y = planover[areaFlag];
            } else if (areaFlag == 1) {
                INS_para.all_X = coordinateTransformationX(21);
                INS_para.all_Y = visited[photokey][0][2];
            } else if (areaFlag == 2) {
                INS_para.all_X = visited[photokey][0][1];
                INS_para.all_Y = planover[areaFlag];
            }
            INS_para.Now_go = 0;
            INS_para.Now_X = 0;
            INS_para.Now_Y = 0;

            // pwm_duty(PWM4_MODULE2_CHA_C30, 2500); //舵机打角
            // systick_delay_ms(500);
            for (carryi = 6500; carryi > 2500; carryi = carryi - 100) {
                pwm_duty(PWM4_MODULE2_CHA_C30, carryi);
                if (carryi == 6100) {

                    gpio_set(B10, 0);
                }
                systick_delay_ms(5);
            }
            pwm_duty(PWM4_MODULE2_CHA_C30, 6500); //舵机打角 2500下去 5000是上来

            // pwm_duty(PWM4_MODULE2_CHA_C30, 0);
            holdFlag = 0;
            // visited[photokey][0][0] = 0;
            carryFlag = 2;
            carryover = 0;
            PlaceFlag = 1;
        }
    }
}

void carry_Init(void)
{
    pwm_init(PWM4_MODULE2_CHA_C30, 333, 6500);
    gpio_init(B10, GPO, 0, GPIO_PIN_CONFIG); //高电平吸附
}

float Angle_LiveUpdate(INS2DPara* INS_para)
{
    float liveAngle = 0;

    XXstopgo = visited[photokey][0][1] - INS_para->all_X;
    YXstopgo = visited[photokey][0][2] - INS_para->all_Y;
    if ((YXstopgo > -1.5) && (YXstopgo < 1.5)) {
        if (XXstopgo > 0)
            liveAngle = 0;
        else if (XXstopgo < 0)
            liveAngle = Pi;
    } else if ((XXstopgo > -1.5) && (XXstopgo < 1.5)) {
        if (YXstopgo > 0)
            liveAngle = Pi / 2;
        else if (XXstopgo < 0)
            liveAngle = -1 * Pi / 2;
    } else {
        liveAngle = atan(YXstopgo / XXstopgo);
    }
    return liveAngle;
}

/**************************************************************************/
//————————————————路径规划——————————————
//注意在使用这个函数前要将A4纸上的
//该函数得到应该往x和y方向走的距离以及总距离
//该函数需要每次搬运完之后都运行一次
void plan_Init(void)
{
    planCount++;
    float Xstopgo = 0;
    float Ystopgo = 0;
    DistanceCalculate(&INS_para);
    photokey = GoalSeeking();
    visited[photokey][0][0] = 0; //应在确定位置是否到达图片地点后进行赋0

    if (planCount == 1) {
        Xstopgo = visited[photokey][0][1] + 2 * 20 * (1.0 / 4.0) - INS_para.all_X;
        Ystopgo = visited[photokey][0][2] - INS_para.all_Y - 0.8 * 20 * (1.0 / 4.0);
    } else {
        Xstopgo = visited[photokey][0][1] - INS_para.all_X;
        Ystopgo = visited[photokey][0][2] - INS_para.all_Y;

        if (Xstopgo > 0)
            Xstopgo += 0.83 * 20 * (1.0 / 4.0);
        else if (Xstopgo < 0)
            Xstopgo -= 1.3 * 20 * (1.0 / 4.0);

        if (Ystopgo > 0)
            Ystopgo += 0.8 * (20 * 0.2697 + 1.516);
        else if (Ystopgo < 0)
            Ystopgo -= 0.8 * (20 * 0.2697 + 1.516);
        // if (Ystopgo >= 0)
        //     Ystopgo = visited[photokey][0][2] + (20 * 0.2697 + 1.516) - INS_para.all_Y;
        // else
        //     Ystopgo = visited[photokey][0][2] - (20 * 0.2697 + 1.516) - INS_para.all_Y;
    }

    // if (Xstopgo >= 0)
    XXstopgo = Xstopgo;
    YXstopgo = Ystopgo;
    // else
    // XXstopgo = Xstopgo - 20 * (1.0 / 4.0);
    photoStopgo = sqrt(Xstopgo * Xstopgo + Ystopgo * Ystopgo);
    //下面这个if可能会出bug，若角度有问题，需要回想一下这个！！！！！
    // if ((Ystopgo > -1.5) && (Ystopgo < 1.5)) {
    //     if (Xstopgo > 0)
    //         targetangle = 0;
    //     else if (Xstopgo < 0)
    //         targetangle = Pi;
    // } else if ((Xstopgo > -1.5) && (Xstopgo < 1.5)) {
    //     if (Ystopgo > 0)
    //         targetangle = Pi / 2;
    //     else if (Xstopgo < 0)
    //         targetangle = -1 * Pi / 2;
    // } else {
    //     targetangle = atan(Ystopgo / Xstopgo);
    // }
}

//该函数计算当前点到未访问的图片的距离
//储存在distance这个数组中
void DistanceCalculate(INS2DPara* INS_para)
{
    int16 photokeyDis = 0;
    while (photokeyDis <= AMOUNT) {
        if (visited[photokeyDis][0][0] != 0) //标志位若不为0则表示该点未被访问
            distance[photokeyDis] = sqrt((INS_para->all_X - visited[photokeyDis][0][1]) * (INS_para->all_X - visited[photokeyDis][0][1]) + (INS_para->all_Y - visited[photokeyDis][0][2]) * (INS_para->all_Y - visited[photokeyDis][0][2]));
        else if (visited[photokeyDis][0][0] == 0)
            distance[photokeyDis] = 0;
        photokeyDis++;
    }
}

//寻找下一个目标
//返回标志值
int16 GoalSeeking(void)
{
    int16 photokeyGoal = 0;
    int16 i, seekFlag = 0;
    float distanceMin = 0;
    for (i = 0; i < AMOUNT; i++) {
        if (distanceMin == 0) { // distanceMin的一个初始化 只跑一遍
            if (visited[i][0][0] != 0) {
                distanceMin = distance[i];
                photokeyGoal = i;
                seekFlag++;
            }
            continue;
        }
        if (visited[i][0][0] != 0) {
            if (distance[i] < distanceMin) {
                distanceMin = distance[i];
                photokeyGoal = i;
            }
            seekFlag++;
        }
    }

    if (seekFlag)
        return photokeyGoal;
    else
        return -1;
}

// //动态规划做旅行商问题, 进一步解决路径规划问题
// float graph[photoN][photoN];
// int placeNumber[photoN][2];
// float dp[photoN][(2 ^ (photoN - 1))];
// //求出dp动态数组
// void TSP_ready()
// {
//     int i, j, k;
//     int reN;
//     //自适应场地图片数量而确定数组大小
//     for (i = 0; i < photoN; i++) {
//         if ((placeNumber[i][0] == 0) && (placeNumber[i][1] == 0)) {
//             reN = i + 1;
//             break;
//         }
//     }
//     //初始化graph数组，这个数组表示各个点之间的距离
//     for (i = 0; i < reN; i++) {
//         for (j = i; j < reN; j++) {
//             if (i == j)
//                 graph[i][j] = 0;
//             graph[i][j] = sqrt((pow((placeNumber[i][0] - placeNumber[j][0]), 2))
//                 + (pow((placeNumber[i][1] - placeNumber[j][1]), 2)));
//             graph[j][i] = graph[i][j];
//         }
//     }
//     // dp数组的第一列数据和graph中相同
//     for (i = 0; i < photoN; i++)
//         dp[i][0] = graph[i][0];
//     //一列一列遍历
//     for (j = 1; j < pow(2, photoN); j++) {
//         for (i = 1; i < photoN; i++) {
//             dp[i][j] = 0;
//             if (((j >> (i - 1)) & 1) == 1) // 如果j中包含i则退出
//                 continue;
//             for (k = 1; k < photoN; k++) {
//                 if (((j >> (k - 1)) & 1) == 0) //如果j中没有k则退出
//                     continue;
//                 if (dp[i][j] > graph[i][k] + dp[k][j ^ (1 << (k - 1))]) //使用异或去掉集合j中的节点k
//                     dp[i][j] = graph[i][k] + dp[k][j ^ (1 << (k - 1))];
//             }
//         }
//     }
// }

/**************************************************************************/
//————————————————位置修正——————————————
void RevisePlace_Bias(PlaceBiasPara* plpara)
{
    plpara->Xbias = (int16)position_delta[1];
    plpara->Ybias = (int16)position_delta[0];
    plpara->Xout = placebiasPID(&Bparax, 0, plpara->Xbias);
    plpara->Yout = placebiasPID(&Bparay, 0, plpara->Ybias);
}

/**************************************************************************/
//————————————————PS2手柄——————————————
void PS2_Init(void)
{
    gpio_init(C7, GPI, 0, SPEED_50MHZ | PULLDOWN_100K);
    gpio_init(C6, GPO, 0, GPIO_PIN_CONFIG);
    gpio_init(C16, GPO, 0, GPIO_PIN_CONFIG);
    gpio_init(C17, GPO, 0, GPIO_PIN_CONFIG);

    // gpio_init(C6, GPO, 0, GPIO_PIN_CONFIG);
    // gpio_init(C16, GPO, 0, GPIO_PIN_CONFIG);
    // gpio_init(C17, GPO, 0, GPIO_PIN_CONFIG);
}

//向手柄发送命令
void PS2_Cmd(uint8 CMD)
{
    volatile uint16 ref = 0x01;
    Data[1] = 0;
    for (ref = 0x01; ref < 0x0100; ref <<= 1) {
        if (ref & CMD) {
            DO_H; //输出以为控制位
        } else
            DO_L;

        CLK_H; //时钟拉高
        systick_delay_us(50);
        CLK_L;
        systick_delay_us(50);
        CLK_H;
        if (DI)
            Data[1] = ref | Data[1];
    }
}
//判断是否为红灯模式
//返回值；0，红灯模式
//		  其他，其他模式
uint8 PS2_RedLight(void)
{
    CS_L;
    PS2_Cmd(Comd[0]); //开始命令
    PS2_Cmd(Comd[1]); //请求数据
    CS_H;
    if (Data[1] == 0X73)
        return 0;
    else
        return 1;
}
//读取手柄数据
void PS2_ReadData(void)
{
    volatile uint8 byte = 0;
    volatile uint16 ref = 0x01;

    CS_L;

    PS2_Cmd(Comd[0]); //开始命令
    PS2_Cmd(Comd[1]); //请求数据

    for (byte = 2; byte < 9; byte++) //开始接受数据
    {
        for (ref = 0x01; ref < 0x100; ref <<= 1) {
            CLK_H;
            CLK_L;
            systick_delay_us(50);
            CLK_H;
            if (DI)
                Data[byte] = ref | Data[byte];
        }
        systick_delay_us(50);
    }
    CS_H;
}

//对读出来的PS2的数据进行处理      只处理了按键部分         默认数据是红灯模式  只有一个按键按下时
//按下为0， 未按下为1
uint8 PS2_DataKey()
{
    uint8 index;

    PS2_ClearData();
    PS2_ReadData();

    Handkey = (Data[4] << 8) | Data[3]; //这是16个按键  按下为0， 未按下为1
    for (index = 0; index < 16; index++) {
        if ((Handkey & (1 << (MASK[index] - 1))) == 0)
            return index + 1;
    }
    return 0; //没有任何按键按下
}

//得到一个摇杆的模拟量	 范围0~256
uint8 PS2_AnologData(uint8 button)
{
    return Data[button];
}

//清除数据缓冲区
void PS2_ClearData()
{
    uint8 a;
    for (a = 0; a < 9; a++)
        Data[a] = 0x00;
}

/**************************************************************************/
//————————————————蓝牙串口——————————————
int fputc(int ch, FIL* f)
{
    uint32_t temp = ch;
    uart_putchar(USART_1, temp);
    return ch;
}

void blueteeth_Init(void)
{
    uart_init(USART_1, 115200, UART1_TX_B12, UART1_RX_B13);
    NVIC_SetPriority(LPUART1_IRQn, 15);
    uart_rx_irq(USART_1, 1);

    //配置串口接收的缓冲区及缓冲区长度
    example_receivexfer.dataSize = 1;
    example_receivexfer.data = &example_rx_buffer;
    //设置中断函数
    uart_set_handle(USART_1, &example_g_lpuartHandle, example_uart_callback, NULL, 0, example_receivexfer.data, 1);
}
void uart4_init(void)
{
    uart_init(USART_4, 9600, UART4_TX_C16, UART4_RX_C17);
    NVIC_SetPriority(LPUART4_IRQn, 15);
    uart_rx_irq(USART_4, 1);
    //配置串口接收的缓冲区及缓冲区长度
    example_receivexfer4.dataSize = 1;
    example_receivexfer4.data = &example_rx_buffer4;
    //设置中断函数
    uart_set_handle(USART_4, &example_g_lpuartHandle4, example_uart4_callback, NULL, 0, example_receivexfer4.data, 1);
}

int pointNum = 0;
void example_uart4_callback(LPUART_Type* base, lpuart_handle_t* handle, status_t status, void* userData)
{
    // printf("%d", 4);
    uart_rx_irq(USART_4, 0);
    uart4_count++;
    if (kStatus_LPUART_RxIdle == status) {
        //数据已经被写入到了 之前设置的BUFF中
        //本例程使用的BUFF为 example_rx_buffer
        uint8 mid = example_rx_buffer4;
        if (uart4_index < 8) {
            if (mid != 32) {
                switch (uart4_index) {
                case 0:
                    if (mid != '(') {
                        for (int i = 0; i < 8; i++) {
                            uart4_databuffer[i] = '\0';
                            uart4_index = 0;
                        }
                    } else {
                        uart4_databuffer[uart4_index] = mid;
                        uart4_index++;
                    }
                    break;
                case 2:
                    if (mid != ',') {
                        for (int i = 0; i < 8; i++) {
                            uart4_databuffer[i] = '\0';
                            uart4_index = 0;
                        }
                    } else {
                        uart4_databuffer[uart4_index] = mid;
                        uart4_index++;
                    }
                    break;
                case 4:
                    if (mid != ',') {
                        for (int i = 0; i < 8; i++) {
                            uart4_databuffer[i] = '\0';
                            uart4_index = 0;
                        }
                    } else {
                        uart4_databuffer[uart4_index] = mid;
                        uart4_index++;
                    }

                    break;
                case 6:
                    if (mid != ')') {
                        for (int i = 0; i < 8; i++) {
                            uart4_databuffer[i] = '\0';
                            uart4_index = 0;
                        }
                    } else {
                        uart4_databuffer[uart4_index] = mid;
                        uart4_index++;
                    }
                    break;
                default:
                    uart4_databuffer[uart4_index] = mid;
                    uart4_index++;
                    break;
                }
                // uart4_databuffer[uart4_index] = mid;
                // uart4_index++;
            } else {
                if (uart4_index == 7) {
                    uart_putbuff(USART_1, uart4_databuffer, uart4_index);
                    if (uart4_databuffer[0] == 40) {

                        PlaceFlag = uart4_databuffer[5];
                        if (PlaceFlag == 7) // 7代表原来的0，为了避开串口的小问题
                            PlaceFlag = 0;
                        if (PlaceFlag == 6)
                            PlaceFlag = 1;
                        if (PlaceFlag == 9) {
                            if (pointNum < 12) {
                                visited[pointNum][0][0] = 1;
                                visited[pointNum][0][1] = (int)(uart4_databuffer[1]);
                                visited[pointNum][0][2] = (int)(uart4_databuffer[3]);
                                pointNum++;
                            } 
														//else if (pointNum == 12) {
                            //    pointNum = 0;
                            //}
                        }
                        else if (PlaceFlag == 0) { //调整位置状态
                            position_delta[0] = (int)uart4_databuffer[1];
                            position_delta[1] = (int)uart4_databuffer[3];
                            RevisePlace_Bias(&plpara); // openRAT修正部分
                            // printf("%d,%d\n", position_delta[0], position_delta[1]);
                        } else if (PlaceFlag == 1) { //进识别状态
                            position_delta[0] = (int)uart4_databuffer[1];
                            classification = position_delta[0];
                            // switch (classification) {
                            // case 0:
                            //     send_msg(USART_1, 123, 456, INS_para.all_Y, INS_para.all_X, GRAPE);
                            //     break;

                            // case 1:
                            //     send_msg(USART_1, 123, 456, INS_para.all_Y, INS_para.all_X, BANANA);
                            //     break;

                            // case 2:
                            //     send_msg(USART_1, 123, 456, INS_para.all_Y, INS_para.all_X, ORANGE);
                            //     break;

                            // case 3:
                            //     send_msg(USART_1, 123, 456, INS_para.all_Y, INS_para.all_X, DURIAN);
                            //     break;

                            // case 4:
                            //     send_msg(USART_1, 123, 456, INS_para.all_Y, INS_para.all_X, APPLE);
                            //     break;

                            // case 5:
                            //     send_msg(USART_1, 123, 456, INS_para.all_Y, INS_para.all_X, STEAMSHIP);
                            //     break;

                            // case 6:
                            //     send_msg(USART_1, 123, 456, INS_para.all_Y, INS_para.all_X, CAR);
                            //     break;

                            // case 7:
                            //     send_msg(USART_1, 123, 456, INS_para.all_Y, INS_para.all_X, TRAINS);
                            //     break;

                            // case 8:
                            //     send_msg(USART_1, 123, 456, INS_para.all_Y, INS_para.all_X, PLANE);
                            //     break;

                            // case 9:
                            //     send_msg(USART_1, 123, 456, INS_para.all_Y, INS_para.all_X, COACH);
                            //     break;

                            // case 10:
                            //     send_msg(USART_1, 123, 456, INS_para.all_Y, INS_para.all_X, CATTLE);
                            //     break;

                            // case 11:
                            //     send_msg(USART_1, 123, 456, INS_para.all_Y, INS_para.all_X, PIG);
                            //     break;

                            // case 12:
                            //     send_msg(USART_1, 123, 456, INS_para.all_Y, INS_para.all_X, HORSE);
                            //     break;

                            // case 13:
                            //     send_msg(USART_1, 123, 456, INS_para.all_Y, INS_para.all_X, CAT);
                            //     break;

                            // case 14:
                            //     send_msg(USART_1, 123, 456, INS_para.all_Y, INS_para.all_X, DOG);
                            //     break;
                            // }

                            // printf("%d\n", classification);
                            // uart_putstr(USART_1, "_____________________________________");
                            // uart_putbuff(USART_1, &position_delta[0], 1);
                            count = 0;

                            INS_para.Now_go = 0;
                            INS_para.Now_X = 0;
                            INS_para.Now_Y = 0;
                            INS_para.all_X = visited[photokey][0][1];
                            INS_para.all_Y = visited[photokey][0][2];

                            carryFlag = 1;
                            // expect_stopgo = INS_para.Now_go;//更新停止位置
											}
                    }
                    for (int i = 0; i < 7; i++) {
                        uart4_databuffer[i] = '\0';
                        uart4_index = 0;
                    }
                }
            }

        } else {
            // printf("uart4 out");
            uart_putbuff(USART_1, uart4_databuffer, uart4_index);
            for (int i = 0; i < 7; i++) {
                uart4_databuffer[i] = '\0';
                uart4_index = 0;
            }
        }
    }
    if (kStatus_LPUART_RxHardwareOverrun == status) {
        int a = 1;
        LPUART_ClearStatusFlags(base, kLPUART_RxOverrunFlag);
    }
    handle->rxDataSize
        = example_receivexfer4.dataSize; //还原缓冲区长度
    handle->rxData = example_receivexfer4.data; //还原缓冲区地址

    uart_rx_irq(USART_4, 1);
}

void example_uart_callback(LPUART_Type* base, lpuart_handle_t* handle, status_t status, void* userData)
{
    if (kStatus_LPUART_RxIdle == status) {
        //数据已经被写入到了 之前设置的BUFF中
        //本例程使用的BUFF为 example_rx_buffer
        uart_data = example_rx_buffer; //将数据取出
        uint8 mid = uart_data;
        if (uart1_index < 16) {
            if (mid != 32) {
                uart1_databuffer[uart1_index] = mid;
                uart1_index++;
            } else {
                uart_putbuff(USART_1, uart1_databuffer, uart1_index);
                for (int i = 0; i < 16; i++) {
                    uart1_databuffer[i] = '\0';
                    uart1_index = 0;
                }
            }

        } else {
            // printf("uart1 out");
            uart_putbuff(USART_1, uart1_databuffer, uart1_index);
            for (int i = 0; i < 16; i++) {
                uart1_databuffer[i] = '\0';
                uart1_index = 0;
            }
        }
    }

    handle->rxDataSize
        = example_receivexfer.dataSize; //还原缓冲区长度
    handle->rxData = example_receivexfer.data; //还原缓冲区地址
}

// 16位转字符串
void u16tostr(uint16 dat, char* str)
{
    char temp[10];
    unsigned char i = 0, j = 0;
    i = 0;
    while (dat) {
        temp[i] = dat % 10 + 0x30;
        i++;
        dat /= 10;
    }
    j = i;
    for (i = 0; i < j; i++) {
        str[i] = temp[j - i - 1];
    }
    if (!i) {
        str[i++] = '0';
    }
    str[i] = 0;
}

//字符串转8位
uint8 strtou8(char* str)
{
    uint8 temp = 0;
    uint8 fact = 1;
    unsigned char len = strlen(str);
    unsigned char i;
    for (i = len; i > 0; i--) {
        temp += ((str[i - 1] - 0x30) * fact);
        fact *= 10;
    }
    return temp;
}

//取出float中的小数位和整数位
void print(float num)
{
    int16 integer = 0;
    int16 decimal = 0;
    float mid;
    mid = num;
    integer = (int16)(mid / 1);
    decimal = (int16)((num - integer) * 100);
    printf("%d.%d\n", integer, fabs(decimal));
}

/**************************************************************************/
//————————————————按键控制——————————————
void Key_Init(void)
{
    gpio_interrupt_init(C26, RISING, GPIO_PIN_PS);
    gpio_interrupt_init(C27, RISING, GPIO_PIN_PS);
    gpio_interrupt_init(C4, FALLING, GPIO_PIN_PS);
    gpio_interrupt_init(C31, FALLING, GPIO_PIN_PS);
    // gpio_interrupt_init(C31, RISING, GPIO_PIN_PS);

    NVIC_SetPriority(GPIO2_Combined_16_31_IRQn, 0);
    NVIC_SetPriority(GPIO2_Combined_0_15_IRQn, 0);
}

/**************************************************************************/
//————————————————systick不同定时中断———————————
// void pro_2ms(void)
// {
//     static uint16 SystickCount;
//     if (Pro2msFlag)
//         SystickCount++; //?????????????300ms
//     if (SystickCount > 150) {
//         SpeedRead();
//         PIDduty_Set(&Ppara1);
//         PIDduty_Set(&Ppara2);
//         PIDduty_Set(&Ppara3);
//         PIDduty_Set(&Ppara4);
//     }

//     Pro2msFlag = 0;
// }

/**************************************************************************/
//————————————————屏幕显示显示模块———————————————
void OLED_Show(void)
{
}

/**************************************************************************/
//————————————————互补滤波进行四元数姿态解算————————
//通过采集一定数据求均值计算陀螺仪零点偏移值 陀螺仪零漂初始化
uint8 conFlag = 0;
void GyroOffset_Init(void)
{
    GyroOffset.Xdata = 0;
    GyroOffset.Ydata = 0;
    GyroOffset.Zdata = 0;
    uint16 i = 0;
    systick_delay_ms(100);
    for (i = 0; i < 205; i++) {
        get_icm20602_gyro_spi();

        // GyroOffset.Xdata += icm_gyro_x;
        // GyroOffset.Ydata += icm_gyro_y;
        if (i > 4) {
            GyroOffset.Zdata += icm_gyro_z;
            GyroOffset.gyroz[i - 5] = icm_gyro_z;
        }

        // printf("%d\n", icm_gyro_z);

        systick_delay_ms(5);
    }

    // GyroOffset.Xdata /= 5;
    // GyroOffset.Ydata /= 5;
    GyroOffset.Zdata /= 200;
    for (i = 0; i < 200; i++) {
        icm_data.fangcha += pow(GyroOffset.gyroz[i] - GyroOffset.Zdata, 2);
    }
    icm_data.fangcha /= 200;
    icm_data.yaw = 0; //开机一段时间后给他置0

    conFlag = 1;
}

void AccOffset_Init(void)
{
    AccOffset.Xdata = 0;
    AccOffset.Ydata = 0;
    uint16 i = 0;
    systick_delay_ms(100);
    for (i = 0; i < 205; i++) {
        get_icm20602_accdata_spi();

        if (i > 4) {
            AccOffset.Xdata += icm_acc_x;
            AccOffset.Ydata += icm_acc_y;
            AccOffset.accx[i - 5] = icm_acc_x;
            AccOffset.accy[i - 5] = icm_acc_y;
        }

        // printf("%d\n", icm_gyro_z);

        systick_delay_ms(5);
    }

    AccOffset.Xdata /= 200;
    AccOffset.Ydata /= 200;
    AccOffset.Xdata -= 2;
    AccOffset.Ydata -= 2;
    for (i = 0; i < 200; i++) {
        AccOffset.fangchaX += pow(AccOffset.accx[i] - AccOffset.Xdata, 2);
        AccOffset.fangchaY += pow(AccOffset.accy[i] - AccOffset.Ydata, 2);
    }
    AccOffset.fangchaX /= 200;
    AccOffset.fangchaY /= 200;
    INS_para.Now_Vx = 0; //开机一段时间后给他置0
    INS_para.Now_Vy = 0;
}

//将采集的数值转化为实际物理值, 并对陀螺仪进行去零漂处理
void icmValues_Get(void)
{
    float alpha = 0.3; //一阶低通滤波系数

    get_icm20602_accdata_spi();
    get_icm20602_gyro_spi();

    //一阶低通滤波，单位g
    icm_data.acc_x = (((float)icm_acc_x) * alpha) / 4096 + icm_data.acc_x * (1 - alpha); //加速度计 对应灵敏度: 4096 LSB/g
    icm_data.acc_y = (((float)icm_acc_y) * alpha) / 4096 + icm_data.acc_y * (1 - alpha);
    icm_data.acc_z = (((float)icm_acc_z) * alpha) / 4096 + icm_data.acc_z * (1 - alpha);

    //! 陀螺仪角速度必须转换为弧度制角速度: deg/s -> rad/s
    icm_data.gyro_x = ((float)icm_gyro_x - GyroOffset.Xdata) * Pi / 180 / 16.4f; //陀螺仪 对应灵敏度: 16.4 LSB/dps
    icm_data.gyro_y = ((float)icm_gyro_y - GyroOffset.Ydata) * Pi / 180 / 16.4f;
    icm_data.gyro_z = ((float)icm_gyro_z - GyroOffset.Zdata) * Pi / 180 / 16.4f;

    // printf("%f %f %f %f %f %f %f\n", icm_data.gyro_x * 180 / Pi, icm_data.gyro_y * 180 / Pi, icm_data.gyro_x * 180 / Pi, icm_data.acc_x, icm_data.acc_y, icm_data.acc_z, 5);
}

//互补滤波算法 并计算出相应的变换角
void icmAHRSupdate(ICMdara* icm, Eulerpara* euler_para)
{
    float norm = 0;
    float halfT = 0.5 * delta_T; //采样周期一半
    float vx, vy, vz; //当前姿态计算得来的重力在三轴上的分量
    float ex, ey, ez; //当前加速计测得的重力加速度在三轴上的分量与用当前姿态计算得来的重力在三轴上的分量的误差
    float q0, q1, q2, q3; //声明四元数

    q0 = Q_info.q0; //四元数
    q1 = Q_info.q1;
    q2 = Q_info.q2;
    q3 = Q_info.q3;

    float q0q0 = q0 * q0; //先相乘，方便后续计算
    float q0q1 = q0 * q1;
    float q0q2 = q0 * q2;
    float q0q3 = q0 * q3;
    float q1q1 = q1 * q1;
    float q1q2 = q1 * q2;
    float q1q3 = q1 * q3;
    float q2q2 = q2 * q2;
    float q2q3 = q2 * q3;
    float q3q3 = q3 * q3;

    // if (icm->acc_x * icm->acc_y * icm->acc_z == 0) //加计处于自由落体状态时(此时g = 0)不进行姿态解算
    //     return;

    //对加速度进行归一话
    norm = myRsqrt(icm->acc_x * icm->acc_x + icm->acc_y * icm->acc_y + icm->acc_z * icm->acc_z);
    icm->acc_x = icm->acc_x * norm;
    icm->acc_y = icm->acc_y * norm;
    icm->acc_z = icm->acc_z * norm;

    vx = 2 * (q1q3 - q0q2);
    vy = 2 * (q2 * q3 + q0q1);
    vz = q0q0 - q1q1 - q2q2 + q3q3;

    ex = icm->acc_y * vz - icm->acc_z * vy;
    ey = icm->acc_z * vx - icm->acc_x * vz;
    ez = icm->acc_x * vy - icm->acc_y * vx;

    I_ex += halfT * ex; //误差累加
    I_ey += halfT * ey;
    I_ez += halfT * ez;

    //用PI控制消除误差
    icm->gyro_x = icm->gyro_x + icm_kp * ex + icm_ki * I_ex;
    icm->gyro_y = icm->gyro_y + icm_kp * ey + icm_ki * I_ey;
    icm->gyro_z = icm->gyro_z + icm_kp * ez + icm_ki * I_ez;

    // 一阶龙格库塔法求解四元数微分方程
    q0 = q0 + (-q1 * icm->gyro_x - q2 * icm->gyro_y - q3 * icm->gyro_z) * halfT;
    q1 = q1 + (q0 * icm->gyro_x + q2 * icm->gyro_z - q3 * icm->gyro_y) * halfT;
    q2 = q2 + (q0 * icm->gyro_y - q1 * icm->gyro_z + q3 * icm->gyro_x) * halfT;
    q3 = q3 + (q0 * icm->gyro_z + q1 * icm->gyro_y - q2 * icm->gyro_x) * halfT;

    norm = myRsqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    Q_info.q0 = q0 * norm;
    Q_info.q1 = q1 * norm;
    Q_info.q2 = q2 * norm;
    Q_info.q3 = q3 * norm; //用全局变量记录上一次计算的四元数值

    q0 = Q_info.q0;
    q1 = Q_info.q1;
    q2 = Q_info.q2;
    q3 = Q_info.q3;

    // atan2返回输入坐标点与坐标原点连线与X轴正方形夹角的弧度值
    euler_para->pitch = asin(2 * q0 * q2 - 2 * q1 * q3) * 180 / Pi;
    euler_para->roll = atan2(2 * q2 * q3 + 2 * q0 * q1, -2 * q1 * q1 - 2 * q2 * q2 + 1) * 180 / Pi;
    euler_para->yaw = atan2(2 * q1 * q2 + 2 * q0 * q3, -2 * q2 * q2 - 2 * q3 * q3 + 1) * 180 / Pi;
}

//求倒数平方根
float myRsqrt(float num)
{
    float halfx = 0.5f * num;
    float y = num;
    long i = *(long*)&y;
    i = 0x5f375a86 - (i >> 1);

    y = *(float*)&i;
    y = y * (1.5f - (halfx * y * y));
    y = y * (1.5f - (halfx * y * y));

    return y;
}

// kalman滤波初始化
void KalmanFiler_Init()
{
    float alpha = 0.3;

    get_icm20602_accdata_spi();
    get_icm20602_gyro_spi();

    icm_data.acc_x = (((float)icm_acc_x) * alpha) / 4096 + icm_data.acc_x * (1 - alpha);
    icm_data.acc_y = (((float)icm_acc_y) * alpha) / 4096 + icm_data.acc_y * (1 - alpha);
    icm_data.acc_z = (((float)icm_acc_z) * alpha) / 4096 + icm_data.acc_z * (1 - alpha);

    icm_data.gyro_x = ((float)icm_gyro_x - GyroOffset.Xdata) / 16.4f;
    icm_data.gyro_y = ((float)icm_gyro_y - GyroOffset.Ydata) / 16.4f;
    icm_data.gyro_z = ((float)icm_gyro_z - GyroOffset.Zdata) / 16.4f;

    icm_data.Angle_temp = (atan((icm_data.acc_y / icm_data.acc_z) * (icm_data.acc_z / icm_data.acc_x))) * 180 / Pi;
}

// para accel是对应的当前用加速度算出的角度，GYro是陀螺仪读取的角度
void yaw_kalmanFiler(float Accel, float Gyro)
{
    float Angle_X_Final;
    Angle_X_Final += (Gyro - Q_bias) * dt; //先验估计

    Pdot[0] = Q_angle - PP[0][1] - PP[1][0]; // Pk-先验估计误差协方差的微分

    Pdot[1] = -PP[1][1];
    Pdot[2] = -PP[1][1];
    Pdot[3] = Q_gyro;

    PP[0][0] += Pdot[0] * dt; // Pk-先验估计误差协方差微分的积分
    PP[0][1] += Pdot[1] * dt; // =先验估计误差协方差
    PP[1][0] += Pdot[2] * dt;
    PP[1][1] += Pdot[3] * dt;

    Angle_err = Accel - Angle_X_Final; // zk-先验估计

    PCt_0 = C_0 * PP[0][0];
    PCt_1 = C_0 * PP[1][0];

    E = R_angle + C_0 * PCt_0;

    K_0 = PCt_0 / E;
    K_1 = PCt_1 / E;

    t_0 = PCt_0;
    t_1 = C_0 * PP[0][1];

    PP[0][0] -= K_0 * t_0; //后验估计误差协方差
    PP[0][1] -= K_0 * t_1;
    PP[1][0] -= K_1 * t_0;
    PP[1][1] -= K_1 * t_1;

    Angle_X_Final += K_0 * Angle_err; //后验估计
    yaw_kalman = Angle_X_Final;
    Q_bias += K_1 * Angle_err; //后验估计
    icm_data.gyro_x = Gyro - Q_bias; //输出值（后验估计）的微分 = 角速度
    icm_data.yaw = Angle_X_Final;
}

//矩阵转置
// example:matrixT(a)
void matrixT(float (*matrix)[3])
{
    int i = 0, j = 0;
    float t;
    for (i = 0; i < 3; i++)
        for (j = i; j < 3; j++) {
            t = *(*(matrix + i) + j);
            *(*(matrix + i) + j) = *(*(matrix + j) + i);
            *(*(matrix + j) + i) = t;
        }
}

//矩阵相乘 c为输出矩阵
void MatrixMult(int (*A)[3], int (*B)[3], int (*C)[3])
{
    int s = 0;
    int left = 0;
    int right = 0;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            s = 0;
            for (int k = 0; k < 3; k++) {
                left = *(*(A + i) + k);
                right = *(*(B + k) + j);
                s += left * right;
            }
            *(*(C + i) + j) = s;
        }
}

//惯导参数初始化
void INS_Init(INS2DPara* INS_para)
{
    INS_para->accX_ob = 0;
    INS_para->accY_ob = 0;
    INS_para->Last_Vx = 0;
    INS_para->Last_Vy = 0;

    INS_para->Now_Vx = 0;
    INS_para->Now_Vy = 0;
    INS_para->Now_X = 0;
    INS_para->Now_Y = 0;
}

//对应坐标轴加速度转换
void TurnAcc(INS2DPara* INS_para, ICMdara* icm_data)
{
    float turn = 180 / Pi;
    INS_para->accX_ob = icm_data->acc_x * cos(turn * icm_data->yaw) + icm_data->acc_y * sin(turn * icm_data->yaw);
    INS_para->accY_ob = -icm_data->acc_x * sin(turn * icm_data->yaw) + icm_data->acc_y * cos(turn * icm_data->yaw);
}

// 2D惯导更新算法
float accvx, accvy;
void Update_INS(INS2DPara* INS_para, ICMdara* icm_data, GetV* getv, float dt, PlaceBiasPara* plpara)
{
    //加速度转换
    // TurnAcc(euler_para, INS_para, icm_data);

    //速度更新
    // float beita = 0.5;

    // accvx = accvx + icm_data->acc_x * dt;
    // accvy = accvy + icm_data->acc_y * dt;

    // INS_para->Now_Vx = INS_para->Last_Vx + icm_data->acc_x * dt;
    // INS_para->Last_Vx = beita * getv->get_Vx + (1 - beita) * INS_para->Now_Vx;
    // INS_para->Now_Vy = INS_para->Last_Vy + icm_data->acc_y * dt;
    // INS_para->Last_Vy = beita * getv->get_Vy + (1 - beita) * INS_para->Now_Vy;

    //位置更新

    INS_para->Now_X += 0.9 * getv->get_Vx * dt;
    INS_para->Now_Y += 0.8 * getv->get_Vy * dt * (-1);

    INS_para->all_X += 0.9 * getv->get_Vx * dt;
    INS_para->all_Y += 0.8 * getv->get_Vy * dt * (-1);
    INS_para->Now_go = sqrt(INS_para->Now_X * INS_para->Now_X + INS_para->Now_Y * INS_para->Now_Y);
    // INS_para->all_go = INS_para->Now_go; //暂时不知道有啥用

    // printf("%d,%d,%d,%d\n", (int16)getv->get_Vx, (int16)XVgo, (int16)getv->get_Vy, (int)YVgo);
    // printf("%d\n", (int16)getv->get_Vx);
    // printf("%d,%d,%d,%d\n", (int16)getv->get_Vx, (int16)accvx, (int16)getv->get_Vy, (int16)accvy);
}

kalman_para kalman_dara;
kalman_para AccXkalman_dara;
kalman_para AccYkalman_dara;
float acc_angle = 0;
float gyro_angle = 0;
double gyro_con = 0;
// double yaw = 0;
float alphaA = 0.3;
float alphaB = 0.5;
float dtt = 0.01;
double gyroz_mid;
float accx_mid;
float accy_mid;
void FristHubu_Filer(ICMdara* icm_data, GyroPara* GyroOffset, AccPara* AccOffset, GetV* getv)
{
    static float gyro_angle_Last = 0;
    static float gyro_angle_LastLast = 0;
    gyroz_mid = kalmanfliter(&kalman_dara, icm_gyro_z, GyroOffset->Zdata);
    accx_mid = kalmanfliter(&AccXkalman_dara, icm_acc_x, AccOffset->Xdata);
    accy_mid = kalmanfliter(&AccYkalman_dara, icm_acc_y, AccOffset->Ydata);
    // float hkx, hky;
    // hkx = -100.0f / (4096 - 100) * (icm_acc_x - 100) + 100;
    // hky = -100.0f / (4096 - 100) * (icm_acc_y - 100) + 100;

    // icm_data->acc_x = icm_acc_x;
    // icm_data->acc_y = icm_acc_y;

    icm_data->acc_x = (((float)icm_acc_x) * alphaA) / 4096 + icm_data->acc_x * (1 - alphaA);
    icm_data->acc_y = (((float)icm_acc_y) * alphaA) / 4096 + icm_data->acc_y * (1 - alphaA);
    // icm_data->acc_z = (((float)icm_acc_z) * alphaA) / 4096 + icm_data->acc_z * (1 - alphaA);

    // icm_data->gyro_z = (gyroz_mid - GyroOffset->Zdata) / 16.4f;
    icm_data->gyro_z = gyroz_mid / 16.4f;
    // icm_data->acc_x = accx_mid / 4096;
    // icm_data->acc_y = accy_mid / 4096;

    // acc_angle = atan(icm_data->acc_y / icm_data->acc_x) * (180 / Pi);
    // acc_angle = asin((icm_data->acc_y - hkx) / 4096) * (180 / Pi);

    if (icm_data->gyro_z > 1 || icm_data->gyro_z < -1)
        gyro_angle = icm_data->gyro_z;
    else
        gyro_angle = 0;

    //三阶牛顿科特斯公式
    gyro_con = (dtt / 6) * (gyro_angle + 4 * gyro_angle_Last + gyro_angle_LastLast) + icm_data->yaw;
    gyro_angle_LastLast = gyro_angle_Last;
    gyro_angle_Last = gyro_angle;

    // yaw = (1 - alphaB) * acc_angle + alphaB * gyro_con;  //互补。。。。补不明白，不如直接角速度积分
    // icm_data->yaw = alphaB * gyro_con + (1 - alphaB) * getv->get_angle;
    if (gyro_con < 180 && gyro_con > (-180))
        icm_data->yaw = gyro_con;
    else {
        if (gyro_con > 0)
            icm_data->yaw = gyro_con - 360;
        else
            icm_data->yaw = gyro_con + 360;
    }

    // printf("%d,%d,%d,%d\n", (int16)INS_para.Now_go, (int16)INS_para.Now_X, (int16)INS_para.Now_Y, (int16)icm_data->yaw);
}

void kalmanInit(void)
{
    kalman_dara.R = icm_data.fangcha;
    kalman_dara.P = 0;
    kalman_dara.Q = 0.15;
    kalman_dara.X = 0;

    AccXkalman_dara.R = AccOffset.fangchaX;
    AccXkalman_dara.P = 0;
    AccXkalman_dara.Q = 0.15;
    AccXkalman_dara.X = 0;

    AccYkalman_dara.R = AccOffset.fangchaY;
    AccYkalman_dara.P = 0;
    AccYkalman_dara.Q = 0.15;
    AccYkalman_dara.X = 0;
}

//一阶卡尔曼滤波
float kalmanfliter(kalman_para* data, float z, float dataReal)
{
    float Xpre = data->X - dataReal;
    float Ppre = data->P + data->Q;
    float k = Ppre / (Ppre + data->R);
    data->X = Xpre + k * (z - Xpre);
    data->P = (1 - k) * Ppre;

    return data->X;
}

/**************************************************************************/
//————————————————蜂鸣器——————————————
void BeepRing(unsigned char ring)
{
    if (ring == 0)
        gpio_set(B11, 0);
    else if (ring == 1)
        gpio_set(B11, 1);
}

/**************************************************************************/
//————————————————麦轮速度解算——————————————
//角度是弧度制
// int Stopflag = 0;

// float Vty;
// float Vtx;
void Ctrl4Wheel(int16 speedWant, double angle, int16 w, INS2DPara* INS_para, float StopGo)
{
    // if (PlaceFlag == 0)
    //     StopGo = INS_para->New_stop;

    float Vty;
    float Vtx;
    // static int16 countabs; //小小滤一下波

    //识别状态的标志位PlaceFlag
    // PlaceFlag为0时，车交给openART控制
    //其余走路径规划的过程交给车载RT1064控制

    if (PlaceFlag == 0) {
        //        printf("%d,%d\n", (int16)Bparax.PlaceLastErr, (int16)Bparax.PlaceErr);
        // if ((abs(plpara.Xbias) < 2) && (abs(plpara.Ybias) < 2)) {
        //     // countabs++;
        //     // if (countabs > 500) {
        //     //     speedWant1 = 0;
        //     //     speedWant2 = 0;
        //     //     speedWant3 = 0;
        //     //     speedWant4 = 0;
        //     // }
        // }
        Vtx = beita * plpara.Xout;
        Vty = -beita * plpara.Yout;

        speedWant1 = -(int16)(Vty + Vtx + w * (a + b));
        speedWant2 = -(int16)(Vty - Vtx + w * (a + b));
        speedWant3 = (int16)(Vty - Vtx - w * (a + b));
        speedWant4 = (int16)(Vty + Vtx - w * (a + b));
    } else if (PlaceFlag == 1) {
        // if (INS_para->Now_go > StopGo) {
        //     speedWant1 = 0;
        //     speedWant2 = 0;
        //     speedWant3 = 0;
        //     speedWant4 = 0;
        // } else {
        // Vty = speedWant * sin(angle);
        // Vtx = speedWant * cos(angle);

        speedWant1 = -(int16)(YVgo + XVgo + w * (a + b));
        speedWant2 = -(int16)(YVgo - XVgo + w * (a + b));
        speedWant3 = (int16)(YVgo - XVgo - w * (a + b));
        speedWant4 = (int16)(YVgo + XVgo - w * (a + b));
        if ((fabs(INS_para->Now_X) > (4.0 / 5.0) * fabs(XXstopgo)) && (fabs(INS_para->Now_Y) > (4.0 / 5.0) * fabs(YXstopgo)) && (count == 0)) {
            if ((fabs(YVgo) <= 1) && (fabs(XVgo) <= 1)) {

                uart_putstr(USART_4, "0");
                count = 1;

                // PlaceFlag = 0;
                // uart_putstr(USART_1, "coming adjustment");

                // systick_delay_ms(1000);
            }
            // StopGo = 0; //测试用
        }
        // }
    }
}

void Get4WheelS(GetV* getv)
{

    getv->get_Vx = (-Spara1.speedAct + Spara2.speedAct - Spara3.speedAct + Spara4.speedAct) / 4;
    getv->get_Vy = (Spara1.speedAct + Spara2.speedAct - Spara3.speedAct - Spara4.speedAct) / 4;
    // getv->get_w = (Spara1.speedAct - Spara2.speedAct + Spara3.speedAct - Spara4.speedAct) / (4 * (a + b));

    // getv->get_angle = atan(getv->get_Vy / getv->get_Vx) * (180 / Pi);
}

/**************************************************************************/
//————————————————PID控制——————————————
// PID赋值
void PIDduty_Set(void)
{
    //编码器值赋给PID结构体
    if (ECPULSE1 > 30000)
        Spara1.speedAct = ECPULSE1 - 65535;
    else
        Spara1.speedAct = ECPULSE1;

    if (ECPULSE2 < 30000)
        Spara2.speedAct = ECPULSE2;
    else
        Spara2.speedAct = ECPULSE2 - 65535;

    if (ECPULSE3 > 30000)
        Spara3.speedAct = ECPULSE3 - 65535;
    else
        Spara3.speedAct = ECPULSE3;

    if (ECPULSE4 > 30000)
        Spara4.speedAct = ECPULSE4 - 65535;
    else
        Spara4.speedAct = ECPULSE4;

    int32 speeddutyLf = (int32)speedPID(&Ppara1, &Spara1, speedWant1);
    int32 speeddutyRf = (int32)speedPID(&Ppara2, &Spara2, speedWant2);
    int32 speeddutyLb = (int32)speedPID(&Ppara3, &Spara3, speedWant3);
    int32 speeddutyRb = (int32)speedPID(&Ppara4, &Spara4, speedWant4);

    //蓝牙调参使用
    // u16tostr(Spara1.speedAct, speedLf);
    // u16tostr(Spara2.speedAct, speedRf);
    // u16tostr(Spara3.speedAct, speedLb);
    // u16tostr(Spara4.speedAct, speedRb);

    // uart_putstr(USART_4, "speedLf=");
    // uart_putstr(USART_4, speedLf);

    // uart_putstr(USART_4, ",speedRf=");
    // uart_putstr(USART_4, speedRf);

    // uart_putstr(USART_4, ",speedLb=");
    // uart_putstr(USART_4, speedLb);

    // uart_putstr(USART_4, ",speedRb=");
    // uart_putstr(USART_4, speedRb);

    // uart_putstr(USART_4, "\n");

    // VOFA调试专用
    // printf("%d,%d,%d,%d\n", Spara1.speedAct, Spara2.speedAct, Spara3.speedAct, Spara4.speedAct);
    // printf("%.2f\n", icm_data.yaw);

    // PWM的设置值为前一个PID算出来的值
    Spara1.speedSet = Ppara1.speedDuty;
    Spara2.speedSet = Ppara2.speedDuty;
    Spara3.speedSet = Ppara3.speedDuty;
    Spara4.speedSet = Ppara4.speedDuty;

    left_front(speeddutyLf);
    right_front(-1 * speeddutyRf);
    left_behind(speeddutyLb);
    right_behind(-1 * speeddutyRb);
}

//初始化参数 需要调试后用switch进行情况的分类及其赋值
void speedPID_Init1(speedPIDPara* Spara, PIDpara* Ppara)
{
    Spara->speedErr = 0;
    Spara->speedErrLast = 0;
    Spara->speedErrLastLast = 0;
    Spara->out_P = 0;
    Spara->out_I = 0;
    Spara->out_D = 0;

    Ppara->speedFastKD = 0;
    Ppara->speedFastKP = 4;
    Ppara->speedFastKI = 20;
    Ppara->speedDuty = 0;
    Ppara->middle = 0;
}

void speedPID_Init2(speedPIDPara* Spara, PIDpara* Ppara)
{
    Spara->speedErr = 0;
    Spara->speedErrLast = 0;
    Spara->speedErrLastLast = 0;
    Spara->out_P = 0;
    Spara->out_I = 0;
    Spara->out_D = 0;

    Ppara->speedFastKD = 0;
    Ppara->speedFastKP = 4;
    Ppara->speedFastKI = 20;
    Ppara->speedDuty = 0;
    Ppara->middle = 0;
}

void speedPID_Init3(speedPIDPara* Spara, PIDpara* Ppara)
{
    Spara->speedErr = 0;
    Spara->speedErrLast = 0;
    Spara->speedErrLastLast = 0;
    Spara->out_P = 0;
    Spara->out_I = 0;
    Spara->out_D = 0;

    Ppara->speedFastKD = 0;
    Ppara->speedFastKP = 4;
    Ppara->speedFastKI = 20;
    Ppara->speedDuty = 0;
    Ppara->middle = 0;
}

void speedPID_Init4(speedPIDPara* Spara, PIDpara* Ppara)
{
    Spara->speedErr = 0;
    Spara->speedErrLast = 0;
    Spara->speedErrLastLast = 0;
    Spara->out_P = 0;
    Spara->out_I = 0;
    Spara->out_D = 0;

    Ppara->speedFastKD = 0;
    Ppara->speedFastKP = 4;
    Ppara->speedFastKI = 20;
    Ppara->speedDuty = 0;
    Ppara->middle = 0;
}

//速度环，增量式PID
float speedPID(PIDpara* Ppara, speedPIDPara* Spara, int16 speedWant)
{
    int16 ErrM;

    Spara->speedErr = speedWant - Spara->speedAct;
    Spara->out_P = Spara->speedErr - Spara->speedErrLast;
    Spara->out_I = Spara->speedErr;
    Spara->out_D = Spara->speedErr - 2 * Spara->speedErrLast + Spara->speedErrLastLast;

    Ppara->middle = (int16)(Ppara->speedFastKP * Spara->out_P
        + Ppara->speedFastKI * Spara->out_I
        + Ppara->speedFastKD * Spara->out_D);

    Ppara->speedDuty += Ppara->middle;

    //用阈值限幅
    if (Ppara->speedDuty > 9000)
        Ppara->speedDuty = 9000;
    else if (Ppara->speedDuty < -9000)
        Ppara->speedDuty = -9000;

    ErrM = Spara->speedErrLast;
    Spara->speedErrLast = Spara->speedErr;
    Spara->speedErrLastLast = ErrM;

    return Ppara->speedDuty;
}

//角度环pid初始化
void anglePID_Init(void)
{
    int i;

    Apara.AngleKd = 4;
    Apara.AngleKi = 0.01;
    Apara.AngleKp = 1.2;

    Apara.angleDeriv = 0;
    Apara.angleErr = 0;
    Apara.angleInteg = 0;
    Apara.angleLastErr = 0;
    Apara.AngleOut = 0;
    Apara.out_D = 0;
    Apara.out_I = 0;
    Apara.out_P = 0;
    Apara.PID_yaw = 0;
    Apara.num_integral = 14;
    Apara.list_index = 0;
    for (i = 0; i < Apara.num_integral; i++)
        Apara.list_value[i] = 0;
}

//角度环PID 位置式pid
float anglePID(anglePIDPara* Apara, float Anglewant, ICMdara* icm_data, speedPIDPara* spara1, speedPIDPara* spara2, speedPIDPara* spara3, speedPIDPara* spara4)
{
    //    if ((spara1->speedAct == 0) && (spara2->speedAct == 0) && (spara3->speedAct == 0) && (spara4->speedAct == 0))
    //        icm_data->yaw = 0;
    //    if (icm_data->yaw < 5 || icm_data->yaw > -5)
    //        Apara->PID_yaw = 0;
    //    else
    Apara->PID_yaw = icm_data->yaw;
    Apara->angleErr = Anglewant - Apara->PID_yaw;
    // Apara->angleInteg += Apara->angleErr;

    Apara->out_P = Apara->angleErr;
    Apara->out_I = Apara->angleInteg;
    //////////////////////////////////////////////////////////
    if (Apara->list_index < Apara->num_integral) {
        Apara->list_value[Apara->list_index] = Apara->angleErr;
        Apara->angleInteg += Apara->angleErr;
        Apara->list_index++;
    } else {
        Apara->angleInteg += Apara->angleErr - Apara->list_value[0];
        for (int i = 1; i < Apara->num_integral; i++) {
            Apara->list_value[i - 1] = Apara->list_value[i];
        }
        Apara->list_value[(int)(Apara->num_integral - 1)] = Apara->angleErr;
    }

    //////////////////////////////////////////////////////////
    Apara->out_D = Apara->angleErr - Apara->angleLastErr;

    Apara->angleLastErr = Apara->angleErr;

    Apara->out = Apara->AngleKp * Apara->out_P + Apara->AngleKi * Apara->out_I + Apara->out_D * Apara->AngleKd;

    if (Apara->out > anglePidMax)
        Apara->out = anglePidMax;
    if (Apara->out < -anglePidMax)
        Apara->out = -anglePidMax;

    return Apara->out;
}

void anglebias(void)
{
    float bias;
    bias = anglePID(&Apara, Anglewant, &icm_data, &Spara1, &Spara2, &Spara3, &Spara4);
    // printf("%d\n", (int16)icm_data.yaw);
    expect_w = bias;
}

void placePIDx_Init(placebiasPIDPara* Apara)
{
    int i;

    Apara->PlaceKp = 1.1;
    Apara->PlaceKi = 0.05;
    Apara->PlaceKd = 0.7;

    Apara->PlaceDeriv = 0;
    Apara->PlaceErr = 0;
    Apara->PlaceInteg = 0;
    Apara->PlaceLastErr = 0;
    Apara->PlaceOut = 0;
    Apara->out_D = 0;
    Apara->out_I = 0;
    Apara->out_P = 0;
    Apara->num_integral = 14;
    Apara->list_index = 0;
    for (i = 0; i < Apara->num_integral; i++)
        Apara->list_value[i] = 0;
}

void placePIDy_Init(placebiasPIDPara* Apara)
{
    int i;

    Apara->PlaceKp = 1.8;
    Apara->PlaceKi = 0.03;
    Apara->PlaceKd = 0.3;

    Apara->PlaceDeriv = 0;
    Apara->PlaceErr = 0;
    Apara->PlaceInteg = 0;
    Apara->PlaceLastErr = 0;
    Apara->PlaceOut = 0;
    Apara->out_D = 0;
    Apara->out_I = 0;
    Apara->out_P = 0;
    Apara->num_integral = 14;
    Apara->list_index = 0;
    for (i = 0; i < Apara->num_integral; i++)
        Apara->list_value[i] = 0;
}

float placebiasPID(placebiasPIDPara* Bpara, float Placewant, float placeBias)
{
    //    if ((spara1->speedAct == 0) && (spara2->speedAct == 0) && (spara3->speedAct == 0) && (spara4->speedAct == 0))
    //        icm_data->yaw = 0;
    //    if (icm_data->yaw < 5 || icm_data->yaw > -5)
    //        Apara->PID_yaw = 0;
    //    else
    Bpara->Placebias = placeBias;
    Bpara->PlaceErr = Placewant - Bpara->Placebias;
    // Apara->angleInteg += Apara->angleErr;

    Bpara->out_P = Bpara->PlaceErr;
    //////////////////////////////////////////////////////////
    if (Bpara->list_index < Bpara->num_integral) {
        Bpara->list_value[Bpara->list_index] = Bpara->PlaceErr;
        Bpara->PlaceInteg += Bpara->PlaceErr;
        Bpara->list_index++;
    } else {
        Bpara->PlaceInteg += Bpara->PlaceErr - Bpara->list_value[0];
        for (int i = 1; i < Bpara->num_integral; i++) {
            Bpara->list_value[i - 1] = Bpara->list_value[i];
        }
        Bpara->list_value[(int)(Bpara->num_integral - 1)] = Bpara->PlaceErr;
    }

    //////////////////////////////////////////////////////////
    Bpara->out_I = Bpara->PlaceInteg;
    Bpara->out_D = Bpara->PlaceErr - Bpara->PlaceLastErr;

    Bpara->PlaceLastErr = Bpara->PlaceErr;

    Bpara->out = Bpara->PlaceKp * Bpara->out_P + Bpara->PlaceKi * Bpara->out_I - Bpara->out_D * Bpara->PlaceKd;

    if (Bpara->out > placePidMax)
        Bpara->out = placePidMax;
    if (Bpara->out < -placePidMax)
        Bpara->out = -placePidMax;

    return Bpara->out;
}

void planPIDx_Init(planPIDPara* Planpara)
{
    int i;

    Planpara->PlanKp = 1.0;
    Planpara->PlanKi = 0.3;
    Planpara->PlanKd = 0.1;

    Planpara->PlanDeriv = 0;
    Planpara->PlanErr = 0;
    Planpara->PlanInteg = 0;
    Planpara->PlanLastErr = 0;
    Planpara->PlanOut = 0;
    Planpara->out_D = 0;
    Planpara->out_I = 0;
    Planpara->out_P = 0;
    Planpara->num_integral = 14;
    Planpara->list_index = 0;
    for (i = 0; i < Planpara->num_integral; i++)
        Planpara->list_value[i] = 0;
}

void planPIDy_Init(planPIDPara* Planpara)
{
    int i;

    Planpara->PlanKp = 1.2;
    Planpara->PlanKi = 0.2;
    Planpara->PlanKd = 0.08;

    Planpara->PlanDeriv = 0;
    Planpara->PlanErr = 0;
    Planpara->PlanInteg = 0;
    Planpara->PlanLastErr = 0;
    Planpara->PlanOut = 0;
    Planpara->out_D = 0;
    Planpara->out_I = 0;
    Planpara->out_P = 0;
    Planpara->num_integral = 14;
    Planpara->list_index = 0;
    for (i = 0; i < Planpara->num_integral; i++)
        Planpara->list_value[i] = 0;
}

//路径位置环 位置式pid
float planPID(planPIDPara* Planpara, float photowant, float photoBias)
{
    //    if ((spara1->speedAct == 0) && (spara2->speedAct == 0) && (spara3->speedAct == 0) && (spara4->speedAct == 0))
    //        icm_data->yaw = 0;
    //    if (icm_data->yaw < 5 || icm_data->yaw > -5)
    //        Apara->PID_yaw = 0;
    //    else
    Planpara->Planbias = photoBias;
    Planpara->PlanErr = photowant - Planpara->Planbias;
    // Apara->angleInteg += Apara->angleErr;

    Planpara->out_P = Planpara->PlanErr;
    Planpara->out_I = Planpara->PlanInteg;
    //////////////////////////////////////////////////////////
    if (Planpara->list_index < Planpara->num_integral) {
        Planpara->list_value[Planpara->list_index] = Planpara->PlanErr;
        Planpara->PlanInteg += Planpara->PlanErr;
        Planpara->list_index++;
    } else {
        Planpara->PlanInteg += Planpara->PlanErr - Planpara->list_value[0];
        for (int i = 1; i < Planpara->num_integral; i++) {
            Planpara->list_value[i - 1] = Planpara->list_value[i];
        }
        Planpara->list_value[(int)(Planpara->num_integral - 1)] = Planpara->PlanErr;
    }

    //////////////////////////////////////////////////////////
    Planpara->out_D = Planpara->PlanErr - Planpara->PlanLastErr;

    Planpara->PlanLastErr = Planpara->PlanErr;

    Planpara->out = Planpara->PlanKp * Planpara->out_P + Planpara->PlanKi * Planpara->out_I + Planpara->out_D * Planpara->PlanKd;

    if (Planpara->out > planPIDMax)
        Planpara->out = planPIDMax;
    if (Planpara->out < -planPIDMax)
        Planpara->out = -planPIDMax;

    return Planpara->out;
}

/**************************************************************************/
//————————————————编码器速度获取——————————————
void SpeedRead_Init(void) //编码器初始化
{
    qtimer_quad_init(QTIMER_1, QTIMER1_TIMER0_C0, QTIMER1_TIMER1_C1);
    qtimer_quad_init(QTIMER_1, QTIMER1_TIMER2_C2, QTIMER1_TIMER3_C24);
    qtimer_quad_init(QTIMER_2, QTIMER2_TIMER0_C3, QTIMER2_TIMER3_C25);
    qtimer_quad_init(QTIMER_3, QTIMER3_TIMER2_B18, QTIMER3_TIMER3_B19);
}

void SpeedRead(void)
{
    //获取速度
    ECPULSE1 = qtimer_quad_get(QTIMER_1, QTIMER1_TIMER0_C0);
    ECPULSE2 = qtimer_quad_get(QTIMER_1, QTIMER1_TIMER2_C2);
    ECPULSE3 = qtimer_quad_get(QTIMER_2, QTIMER2_TIMER0_C3);
    ECPULSE4 = qtimer_quad_get(QTIMER_3, QTIMER3_TIMER2_B18);

    //清除
    qtimer_quad_clear(QTIMER_1, QTIMER1_TIMER0_C0);

    qtimer_quad_clear(QTIMER_1, QTIMER1_TIMER2_C2);
    qtimer_quad_clear(QTIMER_2, QTIMER2_TIMER0_C3);
    qtimer_quad_clear(QTIMER_3, QTIMER3_TIMER2_B18);
}

/**************************************************************************/
//————————————————电机控制————————————————
void speed_Init(void) // pwm初始化
{
    //前轮
    pwm_init(PWM2_MODULE3_CHA_D2, 17 * 1000, 0); //左前
    pwm_init(PWM2_MODULE3_CHB_D3, 17 * 1000, 0);

    pwm_init(PWM1_MODULE3_CHA_D0, 17 * 1000, 0); //右前
    pwm_init(PWM1_MODULE3_CHB_D1, 17 * 1000, 0);

    //后轮
    pwm_init(PWM1_MODULE1_CHA_D14, 17 * 1000, 0); //左后
    pwm_init(PWM1_MODULE1_CHB_D15, 17 * 1000, 0);

    pwm_init(PWM1_MODULE0_CHA_D12, 17 * 1000, 0); //右后
    pwm_init(PWM1_MODULE0_CHB_D13, 17 * 1000, 0);
}

void left_front(int32 motor) //左前轮赋值
{
    if (motor > 0) {
        pwm_duty(PWM2_MODULE3_CHA_D2, motor);
        pwm_duty(PWM2_MODULE3_CHB_D3, 0);
    } else {
        pwm_duty(PWM2_MODULE3_CHA_D2, 0);
        pwm_duty(PWM2_MODULE3_CHB_D3, -motor);
    }
}

void right_front(int32 motor) //右前轮赋值
{
    if (motor > 0) {
        pwm_duty(PWM1_MODULE3_CHA_D0, motor);
        pwm_duty(PWM1_MODULE3_CHB_D1, 0);
    } else {
        pwm_duty(PWM1_MODULE3_CHA_D0, 0);
        pwm_duty(PWM1_MODULE3_CHB_D1, -motor);
    }
}

void left_behind(int32 motor) //左后轮赋值
{
    if (motor > 0) {
        pwm_duty(PWM1_MODULE1_CHA_D14, motor);
        pwm_duty(PWM1_MODULE1_CHB_D15, 0);
    } else {
        pwm_duty(PWM1_MODULE1_CHA_D14, 0);
        pwm_duty(PWM1_MODULE1_CHB_D15, -motor);
    }
}

void right_behind(int32 motor) //右后轮赋值
{
    if (motor > 0) {
        pwm_duty(PWM1_MODULE0_CHA_D12, motor);
        pwm_duty(PWM1_MODULE0_CHB_D13, 0);
    } else {
        pwm_duty(PWM1_MODULE0_CHA_D12, 0);
        pwm_duty(PWM1_MODULE0_CHB_D13, -motor);
    }
}
