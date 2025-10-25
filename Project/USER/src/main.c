/**********************************************************************************************************************
 * COPYRIGHT NOTICE
 * Copyright (c) 2019,逐飞科技
 * All rights reserved.
 * 技术讨论QQ群：一群：179029047(已满)  二群：244861897
 *
 * 以下所有内容版权均属逐飞科技所有，未经允许不得用于商业用途，
 * 欢迎各位使用并传播本程序，修改内容时必须保留逐飞科技的版权声明。
 *
 * @file       		main
 * @company	   		成都逐飞科技有限公司
 * @author     		逐飞科技(QQ3184284598)
 * @version    		查看doc内version文件 版本说明
 * @Software 		IAR 8.3 or MDK 5.28
 * @Target core		NXP RT1064DVL6A
 * @Taobao   		https://seekfree.taobao.com/
 * @date       		2019-04-30
 ********************************************************************************************************************/

//整套推荐IO查看Projecct文件夹下的TXT文本

//打开新的工程或者工程移动了位置务必执行以下操作
//第一步 关闭上面所有打开的文件
//第二步 project  clean  等待下方进度条走完

//下载代码前请根据自己使用的下载器在工程里设置下载器为自己所使用的

#include "headfile.h"

#define DATA_SEND_UART USART_8

extern uint8 PS_Flag;
extern uint16 PS2_speedx;
extern uint16 PS2_speedy;
extern uint16 PS2_a;
extern uint16 PS2_speed;
extern uint16 PS2_w;

extern uint8 uart_data;
extern uint8_t uart_send;

extern int32 motor1;
extern int32 motor2;
extern int32 motor3;
extern int32 motor4;

//四个轮PID
extern PIDpara Ppara1;
extern PIDpara Ppara2;
extern PIDpara Ppara3;
extern PIDpara Ppara4;

//速度环参数
extern speedPIDPara Spara1;
extern speedPIDPara Spara2;
extern speedPIDPara Spara3;
extern speedPIDPara Spara4;
extern float Anglewant;

//速度的期望值
extern int16 speedWant1;
extern int16 speedWant2;
extern int16 speedWant3;
extern int16 speedWant4;

//角度环
extern anglePIDPara* Apara;
extern float Anglewant;

extern ICMdara icm_data;
extern Eulerpara euler_para;
extern INS2DPara INS_para;

extern uint16 Flag_Speed;
extern uint16 Flag_F;
int8 PlaceFlag = 1;

int16 expect_speed;
double expect_angle = 0;
int16 expect_w = 0;
float expect_stopgo;

extern PlaceBiasPara plpara;
extern placebiasPIDPara Bparax;
extern placebiasPIDPara Bparay;

extern float targetdistance;
extern float targetangle;
extern float photoStopgo;
extern float visited[AMOUNT][1][3];
extern planPIDPara PlanXpara;
extern planPIDPara PlanYpara;

extern float XXstopgo;
extern float YXstopgo;

extern uint8 classification;
extern int16 out_flag;

int main(void)
{

    DisableGlobalIRQ();
    // SysTick_Config(CLOCK_GetFreq(kCLOCK_CoreSysClk) / 1000U);
    board_init(); //务必保留，本函数用于初始化MPU 时钟 调试串口

    systick_delay_ms(300);
    //此处编写用户代码(例如：外设初始化代码等)
    icm20602_init_spi();
    // PS2_Init();
    // lcd_init();
    // lcd_showstr(0, 0, "seekfree");

    // control();
    placePIDx_Init(&Bparax);
    placePIDy_Init(&Bparay);
    anglePID_Init();
    speed_Init();
    SpeedRead_Init();
    blueteeth_Init();
    uart_init(DATA_SEND_UART, 115200, UART8_TX_D16, UART8_RX_D17);
    uart4_init();
    systick_delay_ms(1000);
    GyroOffset_Init();
    AccOffset_Init();
    INS_Init(&INS_para);
    carryn_Init();
    planPIDx_Init(&PlanXpara);
    planPIDy_Init(&PlanYpara);
    text_Init();
    planover_Init();

    speedPID_Init1(&Spara1, &Ppara1);
    speedPID_Init2(&Spara2, &Ppara2);
    speedPID_Init3(&Spara3, &Ppara3);
    speedPID_Init4(&Spara4, &Ppara4);

    kalmanInit();

    pit_init();
    pit_interrupt_ms(PIT_CH0, 2);
    pit_interrupt_ms(PIT_CH1, 10);
    // // pit_interrupt_ms(PIT_CH2, 2);
    // //    pit_interrupt_ms(PIT_CH3, 3);
    NVIC_SetPriority(PIT_IRQn, 1);
    Key_Init();

    //	right_behind(5000);

    //总中断最后开启
    gpio_init(B9, GPO, 0, GPIO_PIN_CONFIG);
    gpio_init(B11, GPO, 0, GPIO_PIN_CONFIG); //蜂鸣器初始化
    EnableGlobalIRQ(0);

    while (1) {

        // send_msg(DATA_SEND_UART, 123, 456, 1, 2, DOG);
        // systick_delay_ms(2000);
        // gpio_set(B10, 0);

        //  left_front(0);
        //  right_front(0);
        //  left_behind(0);
        //  right_behind(5000);

        // if (uart_data) {
        //     // gpio_set(B9, 1);
        //     // systick_delay_ms(100);
        //     // uart_putstr(USART_1, "I love you!\n");
        //  uart_putchar(USART_1, uart_data);
        //     //  uart_putstr(USART_1, "\n");

        //     // gpio_set(B9, 0);
        //  Anglewant = Anglewant + 20;
        //     //  Apara->AngleKd += 0.1;

        //     // systick_delay_ms(100);

        //     Ctrl4Wheel(0, 0, 0, &INS_para, 0);//蓝牙发任何数据，车都会停下
        //     uart_data = 0;
        //     // uart_data++;
        // }

        if (Flag_Speed == 0) {
            left_front(0);
            right_front(0);
            left_behind(0);
            right_behind(0);
            // Ctrl4Wheel(0, 0, 0);
        }

        if (Flag_Speed) {

            // if (out_flag == 1)
                // OutGarage();
            // else if (out_flag == 0)
                control();
            // else if (out_flag == -1)
            //     BackGarage();

            // printf("%d\n", classification);
            // printf("%d,%d,%d\n", (int32)(targetangle*100), (int32)YXstopgo, (int32)XXstopgo);
            // Ctrl4Wheel(expect_speed, expect_angle, expect_w, &INS_para, expect_stopgo);
        }
        // if (Flag_F == 1) {
        //     if (PS_Flag == 1) {
        //         Ctrl4Wheel(PS2_speed, PS2_a, PS2_w);
        //         gpio_toggle(B9);
        //         systick_delay_ms(100);
        //         PS_Flag = 0;
        //     }
        // }
    }
}
