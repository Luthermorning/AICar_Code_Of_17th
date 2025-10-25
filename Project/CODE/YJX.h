#ifndef _YJX_H
#define _YJX_H

#include "headfile.h"

/**************************************************************************/
//————————————————参数定义————————————————
//裁判系统
// #define DATA_SEND_UART USART_8
typedef enum
{
    CATEGORY_NULL   = 0,        //无类别
    DOG             = 7,        //狗
    HORSE           = 8,        //马
    CAT             = 9,        //猫
    CATTLE          = 10,       //牛
    PIG             = 11,       //猪
    ORANGE          = 13,       //橙子
    APPLE           = 14,       //苹果
    DURIAN          = 15,       //榴莲
    GRAPE           = 16,       //葡萄
    BANANA          = 17,       //香蕉
    TRAINS          = 19,       //火车
    STEAMSHIP       = 20,       //轮船
    PLANE           = 21,       //飞机
    CAR             = 22,       //小轿车
    COACH           = 23,       //大客车
    CARRY           = 54,       //搬运
}category_enum;
//路径规划
#define photoN 30 //场地内图片数量
#define AMOUNT 30
#define Xmax 20//x方向的最大
#define Ymax 22//y方向的最大
#define planPIDMax 25

// PS2手柄操控
#define DI gpio_get(C7) // PB12  输入

#define DO_H gpio_set(C6, 1) //命令位高
#define DO_L gpio_set(C6, 0) //命令位低

#define CS_H gpio_set(C16, 1) // CS拉高
#define CS_L gpio_set(C16, 0) // CS拉低

#define CLK_H gpio_set(C17, 1) //时钟拉高
#define CLK_L gpio_set(C17, 0) //时钟拉低
// These are our button constants
#define PSB_SELECT 1
#define PSB_L3 2
#define PSB_R3 3
#define PSB_START 4
#define PSB_PAD_UP 5
#define PSB_PAD_RIGHT 6
#define PSB_PAD_DOWN 7
#define PSB_PAD_LEFT 8
#define PSB_L2 9
#define PSB_R2 10
#define PSB_L1 11
#define PSB_R1 12
#define PSB_GREEN 13
#define PSB_RED 14
#define PSB_BLUE 15
#define PSB_PINK 16
#define PSB_TRIANGLE 13
#define PSB_CIRCLE 14
#define PSB_CROSS 15
#define PSB_SQUARE 26
// These are stick values
#define PSS_RX 5 //右摇杆X轴数据
#define PSS_RY 6
#define PSS_LX 7
#define PSS_LY 8

extern uint8 Data[9];
extern uint16 MASK[16];
extern uint16 Handkey;

//惯性导航(陀螺仪 加速度计)
#define delta_T 0.005f // 采样周期5ms
#define Pi 3.1415926f
#define anglePidMax 65
#define placePidMax 25

typedef struct {
    float Xbias;
    float Ybias;
    float Xout;
    float Yout;
} PlaceBiasPara;

typedef struct { // 2D惯导中运用到的所有参数
    //加速度转换
    float accX_ob;
    float accY_ob;

    //速度更新
    float Now_Vx;
    float Last_Vx;
    float Now_Vy;
    float Last_Vy;

    //位置更新
    float Now_X;
    float Now_Y;
    float Now_go;

    float New_X;
    float New_Y;
    float New_stop;

    float all_X;
    float all_Y;
    float all_go;

} INS2DPara;

typedef struct { //编码器读到的实际参量
    float get_Vx;
    float get_Vy;
    // float get_w;

    float get_angle;
} GetV;

typedef struct { //陀螺仪零点偏移三轴数据
    float Xdata;
    float Ydata;
    float Zdata;
    int16 gyroz[200];
} GyroPara;

typedef struct { //陀螺仪零点偏移三轴数据
    float Xdata;
    float Ydata;
    int16 accx[200];
    int16 accy[200];

    float fangchaX;
    float fangchaY;
} AccPara;

typedef struct { //陀螺仪处理后的六轴数据
    float gyro_x;
    float gyro_y;
    float gyro_z;

    float acc_x;
    float acc_y;
    float acc_z;

    float Angle_temp;
    float yaw;
    float fangcha;
} ICMdara;

typedef struct { //四元数
    float q0;
    float q1;
    float q2;
    float q3;
} Quaterpara;

typedef struct {
    float pitch; //俯仰角
    float roll; //滚转角
    float yaw; //偏航角
} Eulerpara;

typedef struct kalman {
    float Q;
    float R;
    float X;
    float P;
} kalman_para;

//速度环PID
typedef struct {
    float speedFastKP;
    float speedFastKI;
    float speedFastKD;

    float speedSlowKP;
    float speedSlowKI;
    float speedSlowKD;

    int16 speedDuty;

    int32 middle;
} PIDpara;

//速度环参量
typedef struct {
    /* data */
    int16 speedErr; //当前偏差量
    int16 speedErrLast; //前一次偏差量
    int16 speedErrLastLast; //上上次偏差量

    //速度读取
    int16 speedAct; //实际速度
    int16 speedSet; //上一次PID算出来的速度

    //比例 微分 积分项
    int16 out_P; // PID的比例项
    int16 out_I; // PID的积分项
    int16 out_D; // PID的微分项
} speedPIDPara;

//角度环参量
typedef struct {
    float AngleKp;
    float AngleKi;
    float AngleKd;
    float AngleOut;

    float angleErr; //当前偏差量
    float angleLastErr; //上次的偏差
    float angleInteg; //积分量
    float angleDeriv; //微分量

    float out_P; // PID的比例项
    float out_I; // PID的积分项
    float out_D; // PID的微分项

    float PID_yaw;
    float out;
    int list_index;
    int num_integral;
    float list_value[15];
} anglePIDPara;

//位置环偏移量参量
typedef struct {
    float PlaceKp;
    float PlaceKi;
    float PlaceKd;
    float PlaceOut;

    float Placebias;
    float PlaceErr; //当前偏差量
    float PlaceLastErr; //上次的偏差
    float PlaceInteg; //积分量
    float PlaceDeriv; //微分量

    float out_P; // PID的比例项
    float out_I; // PID的积分项
    float out_D; // PID的微分项

    float out;
    int list_index;
    int num_integral;
    float list_value[15];
} placebiasPIDPara;

//路径位置环参量
typedef struct {
    float PlanKp;
    float PlanKi;
    float PlanKd;
    float PlanOut;

    float Planbias;
    float PlanErr; //当前偏差量
    float PlanLastErr; //上次的偏差
    float PlanInteg; //积分量
    float PlanDeriv; //微分量

    float out_P; // PID的比例项
    float out_I; // PID的积分项
    float out_D; // PID的微分项

    float out;
    int list_index;
    int num_integral;
    float list_value[15];
} planPIDPara;

/**************************************************************************/
//————————————————函数声明————————————————
//裁判系统
void send_msg(UARTN_enum uartn, uint16 second, uint16 msecond, uint8 img_pos_x, uint8 img_pos_y, category_enum cg);
//总控制台
void BackGarage(void);
void OutGarage(void);
void text_Init(void);
void planover_Init(void);
float coordinateTransformationX(int16 targetPiont);
float coordinateTransformationY(int16 targetPiont);
float nibianhuanzuobiaoY(float zhi);
float nibianhuanzuobiaoX(float zhi);
void control(void);
void carry_Init(void);
float Angle_LiveUpdate(INS2DPara* INS_para);
//路径规划
void plan_Init(void);
void DistanceCalculate(INS2DPara* INS_para);
int16 GoalSeeking(void);
void planPIDx_Init(planPIDPara* Planpara);
void planPIDy_Init(planPIDPara* Planpara);
float planPID(planPIDPara* Planpara, float photowant, float photoBias);
// void TSP_ready();
//位置修正
void RevisePlace_Bias(PlaceBiasPara* plpara);
void placePIDx_Init(placebiasPIDPara* Apara);
void placePIDy_Init(placebiasPIDPara* Apara);
float placebiasPID(placebiasPIDPara* Bpara, float Placewant, float placeBias);
// PS2手柄通信
void PS2_Init(void);
void PS2_Cmd(uint8 CMD);
uint8 PS2_RedLight(void);
void PS2_ReadData(void);
uint8 PS2_DataKey();
uint8 PS2_AnologData(uint8 button);
void PS2_ClearData();
//蓝牙串口
int fputc(int ch, FIL* f);
void print(float num);
void blueteeth_Init(void);
void uart4_init(void);
void example_uart_callback(LPUART_Type* base, lpuart_handle_t* handle, status_t status, void* userData);
void example_uart4_callback(LPUART_Type* base, lpuart_handle_t* handle, status_t status, void* userData);
void u16tostr(uint16 dat, char* str);
uint8 strtou8(char* str);
//按键
void Key_Init(void);
// systick的2ms中断函数
//  void pro_2ms(void);
// OLED显示
void OLED_Show(void);
// 2D惯性导航解算
void INS_Init(INS2DPara* INS_para);
void TurnAcc(INS2DPara* INS_para, ICMdara* icm_data); //加速度坐标轴转换
void Update_INS(INS2DPara* INS_para, ICMdara* icm_data, GetV* getv, float dt, PlaceBiasPara* plpara); //速度位置更新
//陀螺仪参数获得
void GyroOffset_Init(void);
void AccOffset_Init(void);
void icmValues_Get(void);
// kalman滤波求角
void KalmanFiler_Init();
void yaw_kalmanFiler(float Accel, float Gyro);
void matrixT(float (*matrix)[3]); //矩阵转置
void MatrixMult(int (*A)[3], int (*B)[3], int (*C)[3]); //矩阵乘法
// kalman滤波读角
void kalmanInit(void);
float kalmanfliter(kalman_para* data, float z, float dataReal);
//互补滤波求欧拉角
void icmAHRSupdate(ICMdara* icm, Eulerpara* euler_para);
float myRsqrt(float num);
//一阶互补滤波
void FristHubu_Filer(ICMdara* icm_data, GyroPara* GyroOffset, AccPara* AccOffset, GetV* getv);
//蜂鸣器
void BeepRing(unsigned char ring);
//麦轮速度解算
void Ctrl4Wheel(int16 speedWant, double angle, int16 w, INS2DPara* INS_para, float StopGo);
void Get4WheelS(GetV* getv);
// PID控制
void PIDduty_Set(void);
void speedPID_Init1(speedPIDPara* Spara, PIDpara* Ppara);
void speedPID_Init2(speedPIDPara* Spara, PIDpara* Ppara);
void speedPID_Init3(speedPIDPara* Spara, PIDpara* Ppara);
void speedPID_Init4(speedPIDPara* Spara, PIDpara* Ppara);
float speedPID(PIDpara* Ppara, speedPIDPara* Spara, int16 speedWant);
void anglePID_Init(void);
float anglePID(anglePIDPara* Apara, float Anglewant, ICMdara* icm_data, speedPIDPara* spara1, speedPIDPara* spara2, speedPIDPara* spara3, speedPIDPara* spara4);
void anglebias(void);
//编码器速度获取
void SpeedRead_Init(void);
void SpeedRead(void);
//电机控制
void speed_Init(void);
void left_front(int32 motor1);
void right_front(int32 motor1);
void left_behind(int32 motor1);
void right_behind(int32 motor1);

#endif
