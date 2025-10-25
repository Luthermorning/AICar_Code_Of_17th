/*********************************************************************************************************************
 * COPYRIGHT NOTICE
 * Copyright (c) 2019,逐飞科技
 * All rights reserved.
 * 技术讨论QQ群：一群：179029047(已满)  二群：244861897
 *
 * 以下所有内容版权均属逐飞科技所有，未经允许不得用于商业用途，
 * 欢迎各位使用并传播本程序，修改内容时必须保留逐飞科技的版权声明。
 *
 * @file       		isr
 * @company	   		成都逐飞科技有限公司
 * @author     		逐飞科技(QQ3184284598)
 * @version    		查看doc内version文件 版本说明
 * @Software 		IAR 8.3 or MDK 5.28
 * @Target core		NXP RT1064DVL6A
 * @Taobao   		https://seekfree.taobao.com/
 * @date       		2019-04-30
 ********************************************************************************************************************/

#include "isr.h"
#include "headfile.h"

uint8 PS_Flag;
uint16 PS2_speedx;
uint16 PS2_speedy;
uint16 PS2_a;
uint16 PS2_speed;
uint16 PS2_w;
uint16 Flag_Speed = 0;
uint16 Flag_F = 0;
extern uint8 conFlag;
extern GyroPara GyroOffset;
extern AccPara AccOffset;
extern ICMdara icm_data;
extern Eulerpara euler_para;
extern INS2DPara INS_para;
extern GetV getv;
extern speedPIDPara Spara1;
extern speedPIDPara Spara2;
extern speedPIDPara Spara3;
extern speedPIDPara Spara4;
extern PlaceBiasPara plpara;

extern float XVgo;
extern float YVgo;
extern float XXstopgo;
extern float YXstopgo;
extern planPIDPara PlanXpara;
extern planPIDPara PlanYpara;

extern uint8 classification;

void CSI_IRQHandler(void)
{
    CSI_DriverIRQHandler(); //调用SDK自带的中断函数 这个函数最后会调用我们设置的回调函数
    __DSB(); //数据同步隔离
}

void PIT_IRQHandler(void)
{
    if (PIT_FLAG_GET(PIT_CH0)) {
        //速度读取和麦轮反解算
        SpeedRead();
        Get4WheelS(&getv);
        Update_INS(&INS_para, &icm_data, &getv, 0.002, &plpara);

        //按键控制进速度环
        if (Flag_Speed) {
            PIDduty_Set();
        }

        XVgo = planPID(&PlanXpara, XXstopgo, INS_para.Now_X);
        YVgo = planPID(&PlanYpara, YXstopgo, INS_para.Now_Y);
        printf("%d,%d,%d,%d,%d\n", (int16)(nibianhuanzuobiaoX(INS_para.Now_X) * 10), (int16)(nibianhuanzuobiaoX(XXstopgo) * 10), (int16)(nibianhuanzuobiaoY(INS_para.Now_Y) * 10), (int16)(nibianhuanzuobiaoY(YXstopgo) * 10), classification);
        PIT_FLAG_CLEAR(PIT_CH0);
    }

    if (PIT_FLAG_GET(PIT_CH1)) {
        // icmValues_Get();
        // icmAHRSupdate(&icm_data, &euler_para);

        // Update_INS(&euler_para, &INS_para, &icm_data, &getv, 0.002);

        if (conFlag) {
            anglebias();
            // KalmanFiler_Init();
            // yaw_kalmanFiler(icm_data.Angle_temp, icm_data.gyro_z);

            get_icm20602_accdata_spi();
            get_icm20602_gyro_spi();
            FristHubu_Filer(&icm_data, &GyroOffset, &AccOffset, &getv);
        }
        PIT_FLAG_CLEAR(PIT_CH1);
    }

    if (PIT_FLAG_GET(PIT_CH2)) {
        PS2_ReadData();
        if (!PS2_RedLight()) {
            PS_Flag = 1;
            systick_delay_ms(50);
            gpio_set(B9, 1);
            PS2_DataKey();
            PS2_speedx = (PS2_AnologData(PSS_LX) - 127) / 3;
            PS2_speedy = (PS2_AnologData(PSS_LY) - 127) / 3;
            PS2_w = (PS2_AnologData(PSS_RX) - 127) / 3;
            PS2_speed = sqrt(PS2_speedx * PS2_speedx + PS2_speedy * PS2_speedy);
            PS2_a = atan(PS2_speedy / PS2_speedx);
        } else { //?ж??????????????????LED???
            gpio_set(B9, 0);
            // Ctrl4Wheel(0, 0, 0);
            systick_delay_ms(50);
        }
        PS2_ClearData();
        PIT_FLAG_CLEAR(PIT_CH2);
    }

    if (PIT_FLAG_GET(PIT_CH3)) {
        PIT_FLAG_CLEAR(PIT_CH3);
    }

    __DSB();
}

void GPIO2_Combined_16_31_IRQHandler(void)
{
    if (GET_GPIO_FLAG(C16)) {
        CLEAR_GPIO_FLAG(C16); //清除中断标志位
    }

    if (GET_GPIO_FLAG(C31)) {
        CLEAR_GPIO_FLAG(C31); //清除中断标志位
    }

    if (GET_GPIO_FLAG(C27)) {
        CLEAR_GPIO_FLAG(C27); //清除中断标志位
        Flag_F = 1;
    }

    if (GET_GPIO_FLAG(C26)) {
        CLEAR_GPIO_FLAG(C26); //清除中断标志位
        Flag_Speed = 0;
    }
}

void GPIO2_Combined_0_15_IRQHandler(void)
{
    if (GET_GPIO_FLAG(C4)) {
        systick_delay_ms(1000);
        Flag_Speed = 1;
        CLEAR_GPIO_FLAG(C4); //清除中断标志位
    }
    if (GET_GPIO_FLAG(MT9V03X_VSYNC_PIN)) {
        //不用清除标志位，标志位在mt9v03x_vsync函数内部会清除
        if (CAMERA_GRAYSCALE == flexio_camera_type)
            mt9v03x_vsync();
    }
    if (GET_GPIO_FLAG(SCC8660_VSYNC_PIN)) {
        //不用清除标志位，标志位在scc8660_vsync函数内部会清除
        if (CAMERA_COLOR == flexio_camera_type)
            scc8660_vsync();
    }
}

/*
GPIO3_Combined_0_15_IRQHandler
此中断函数默认被SD卡检测插入功能占用，如果需要gpio中断建议使用其他IO
或者不使用SD的卡可以将fsl_sdmmc_host.c中的 SDMMCHOST_CARD_DETECT_GPIO_INTERRUPT_HANDLER函数注释掉即可

*/

/*
中断函数名称，用于设置对应功能的中断函数
Sample usage:当前启用了周期定时器中断
void PIT_IRQHandler(void)
{
    //务必清除标志位
    __DSB();
}
记得进入中断后清除标志位
CTI0_ERROR_IRQHandler
CTI1_ERROR_IRQHandler
CORE_IRQHandler
FLEXRAM_IRQHandler
KPP_IRQHandler
TSC_DIG_IRQHandler
GPR_IRQ_IRQHandler
LCDIF_IRQHandler
CSI_IRQHandler
PXP_IRQHandler
WDOG2_IRQHandler
SNVS_HP_WRAPPER_IRQHandler
SNVS_HP_WRAPPER_TZ_IRQHandler
SNVS_LP_WRAPPER_IRQHandler
CSU_IRQHandler
DCP_IRQHandler
DCP_VMI_IRQHandler
Reserved68_IRQHandler
TRNG_IRQHandler
SJC_IRQHandler
BEE_IRQHandler
PMU_EVENT_IRQHandler
Reserved78_IRQHandler
TEMP_LOW_HIGH_IRQHandler
TEMP_PANIC_IRQHandler
USB_PHY1_IRQHandler
USB_PHY2_IRQHandler
ADC1_IRQHandler
ADC2_IRQHandler
DCDC_IRQHandler
Reserved86_IRQHandler
Reserved87_IRQHandler
GPIO1_INT0_IRQHandler
GPIO1_INT1_IRQHandler
GPIO1_INT2_IRQHandler
GPIO1_INT3_IRQHandler
GPIO1_INT4_IRQHandler
GPIO1_INT5_IRQHandler
GPIO1_INT6_IRQHandler
GPIO1_INT7_IRQHandler
GPIO1_Combined_0_15_IRQHandler
GPIO1_Combined_16_31_IRQHandler
GPIO2_Combined_0_15_IRQHandler
GPIO2_Combined_16_31_IRQHandler
GPIO3_Combined_0_15_IRQHandler
GPIO3_Combined_16_31_IRQHandler
GPIO4_Combined_0_15_IRQHandler
GPIO4_Combined_16_31_IRQHandler
GPIO5_Combined_0_15_IRQHandler
GPIO5_Combined_16_31_IRQHandler
WDOG1_IRQHandler
RTWDOG_IRQHandler
EWM_IRQHandler
CCM_1_IRQHandler
CCM_2_IRQHandler
GPC_IRQHandler
SRC_IRQHandler
Reserved115_IRQHandler
GPT1_IRQHandler
GPT2_IRQHandler
PWM1_0_IRQHandler
PWM1_1_IRQHandler
PWM1_2_IRQHandler
PWM1_3_IRQHandler
PWM1_FAULT_IRQHandler
SEMC_IRQHandler
USB_OTG2_IRQHandler
USB_OTG1_IRQHandler
XBAR1_IRQ_0_1_IRQHandler
XBAR1_IRQ_2_3_IRQHandler
ADC_ETC_IRQ0_IRQHandler
ADC_ETC_IRQ1_IRQHandler
ADC_ETC_IRQ2_IRQHandler
ADC_ETC_ERROR_IRQ_IRQHandler
PIT_IRQHandler
ACMP1_IRQHandler
ACMP2_IRQHandler
ACMP3_IRQHandler
ACMP4_IRQHandler
Reserved143_IRQHandler
Reserved144_IRQHandler
ENC1_IRQHandler
ENC2_IRQHandler
ENC3_IRQHandler
ENC4_IRQHandler
TMR1_IRQHandler
TMR2_IRQHandler
TMR3_IRQHandler
TMR4_IRQHandler
PWM2_0_IRQHandler
PWM2_1_IRQHandler
PWM2_2_IRQHandler
PWM2_3_IRQHandler
PWM2_FAULT_IRQHandler
PWM3_0_IRQHandler
PWM3_1_IRQHandler
PWM3_2_IRQHandler
PWM3_3_IRQHandler
PWM3_FAULT_IRQHandler
PWM4_0_IRQHandler
PWM4_1_IRQHandler
PWM4_2_IRQHandler
PWM4_3_IRQHandler
PWM4_FAULT_IRQHandler
Reserved171_IRQHandler
GPIO6_7_8_9_IRQHandler*/