#include "ti_msp_dl_config.h"
#include "motor.h"
#include "key.h"

#define CPUCLK_FREQ                                                     80000000

volatile int32_t Left_Count1 = 0;//左轮脉冲数
volatile int32_t Right_Count1 = 0;//右轮脉冲数
volatile int32_t Left_Count2 = 0;//左轮脉冲数
volatile int32_t Right_Count2 = 0;//右轮脉冲数
volatile uint8_t  Question=0;

volatile float Start_Yaw = 0;

int Q2_state;

int Q3_state;


void Encoder_Init(void)
{
    NVIC_EnableIRQ(GPIO_MULTIPLE_GPIOB_INT_IRQN );
    NVIC_EnableIRQ(KEY_GPIOA_INT_IRQN);
}

void GROUP1_IRQHandler(void)
{
/****************************************************************前轮*****************************************************************************/
    uint32_t gpioA1 = DL_GPIO_getEnabledInterruptStatus(GPIOB, ENCODER_LEFT_Encoder_Left_A1_PIN|ENCODER_RIGHT_Encoder_Right_A1_PIN);
    uint32_t gpioB1 = DL_GPIO_getEnabledInterruptStatus(GPIOB, ENCODER_LEFT_Encoder_Left_B1_PIN|ENCODER_RIGHT_Encoder_Right_B1_PIN);
    if ( (gpioA1&ENCODER_LEFT_Encoder_Left_A1_PIN)==ENCODER_LEFT_Encoder_Left_A1_PIN)
    {
        if(DL_GPIO_readPins(GPIOB, ENCODER_LEFT_Encoder_Left_A1_PIN))//A相上升沿 
        {
            if(DL_GPIO_readPins(GPIOB, ENCODER_LEFT_Encoder_Left_B1_PIN))
                        Left_Count1++;
                    else 
                        Left_Count1--;

        }
        else
        {
             if(DL_GPIO_readPins(GPIOB, ENCODER_LEFT_Encoder_Left_B1_PIN))
                        Left_Count1--;
                    else 
                        Left_Count1++;
        
        }
        DL_GPIO_clearInterruptStatus(GPIOB, ENCODER_LEFT_Encoder_Left_A1_PIN);
    }

    if ( (gpioB1&ENCODER_LEFT_Encoder_Left_B1_PIN)==ENCODER_LEFT_Encoder_Left_B1_PIN)//B相
    {
        if(DL_GPIO_readPins(GPIOB, ENCODER_LEFT_Encoder_Left_B1_PIN))//B相上升沿 
        {
            if(DL_GPIO_readPins(GPIOB, ENCODER_LEFT_Encoder_Left_A1_PIN))
                        Left_Count1--;
                    else 
                        Left_Count1++;

        }
        else
        {
             if(DL_GPIO_readPins(GPIOB, ENCODER_LEFT_Encoder_Left_A1_PIN))
                        Left_Count1++;
                    else 
                        Left_Count1--;
        
        }
        DL_GPIO_clearInterruptStatus(GPIOB, ENCODER_LEFT_Encoder_Left_B1_PIN);
    }

     if ((gpioA1& ENCODER_RIGHT_Encoder_Right_A1_PIN)==ENCODER_RIGHT_Encoder_Right_A1_PIN)
    {
        if (DL_GPIO_readPins(GPIOB , ENCODER_RIGHT_Encoder_Right_A1_PIN)) 
        {
            if(DL_GPIO_readPins(GPIOB , ENCODER_RIGHT_Encoder_Right_B1_PIN))
                Right_Count1++;     // 修正：与左编码器方向统一
            else
                Right_Count1--;
        }


        else
        {
            if(DL_GPIO_readPins(GPIOB , ENCODER_RIGHT_Encoder_Right_B1_PIN))
                Right_Count1--;
            else
                Right_Count1++;
        }
        
        DL_GPIO_clearInterruptStatus(GPIOB, ENCODER_RIGHT_Encoder_Right_A1_PIN);
    }

    if ((gpioB1 & ENCODER_RIGHT_Encoder_Right_B1_PIN)==ENCODER_RIGHT_Encoder_Right_B1_PIN)
    {
        if (DL_GPIO_readPins(GPIOB , ENCODER_RIGHT_Encoder_Right_B1_PIN)) 
        {
            if(DL_GPIO_readPins(GPIOB , ENCODER_RIGHT_Encoder_Right_A1_PIN))
                Right_Count1--;     // 修正：与左编码器方向统一
            else
                Right_Count1++;
        }


        else
        {
            if(DL_GPIO_readPins(GPIOB , ENCODER_RIGHT_Encoder_Right_A1_PIN))
                Right_Count1++;
            else
                Right_Count1--;
        }
        
        DL_GPIO_clearInterruptStatus(GPIOB, ENCODER_RIGHT_Encoder_Right_B1_PIN);
    }
/********************************************************************后轮**********************************************************************/
    uint32_t gpioA2 = DL_GPIO_getEnabledInterruptStatus(GPIOB, ENCODER_LEFT_Encoder_Left_A2_PIN|ENCODER_RIGHT_Encoder_Right_A2_PIN);
    uint32_t gpioB2 = DL_GPIO_getEnabledInterruptStatus(GPIOB, ENCODER_LEFT_Encoder_Left_B2_PIN|ENCODER_RIGHT_Encoder_Right_B2_PIN);
    if ( (gpioA2&ENCODER_LEFT_Encoder_Left_A2_PIN)==ENCODER_LEFT_Encoder_Left_A2_PIN)
    {
        if(DL_GPIO_readPins(GPIOB, ENCODER_LEFT_Encoder_Left_A2_PIN))//A相上升沿 
        {
            if(DL_GPIO_readPins(GPIOB, ENCODER_LEFT_Encoder_Left_B2_PIN))
                        Left_Count2++;
                    else 
                        Left_Count2--;

        }
        else
        {
             if(DL_GPIO_readPins(GPIOB, ENCODER_LEFT_Encoder_Left_B2_PIN))
                        Left_Count2--;
                    else 
                        Left_Count2++;
        
        }
        DL_GPIO_clearInterruptStatus(GPIOB, ENCODER_LEFT_Encoder_Left_A2_PIN);
    }

    if ( (gpioB2&ENCODER_LEFT_Encoder_Left_B2_PIN)==ENCODER_LEFT_Encoder_Left_B2_PIN)//B相
    {
        if(DL_GPIO_readPins(GPIOB, ENCODER_LEFT_Encoder_Left_B2_PIN))//B相上升沿 
        {
            if(DL_GPIO_readPins(GPIOB, ENCODER_LEFT_Encoder_Left_A2_PIN))
                        Left_Count2--;
                    else 
                        Left_Count2++;

        }
        else
        {
             if(DL_GPIO_readPins(GPIOB, ENCODER_LEFT_Encoder_Left_A2_PIN))
                        Left_Count2++;
                    else 
                        Left_Count2--;
        
        }
        DL_GPIO_clearInterruptStatus(GPIOB, ENCODER_LEFT_Encoder_Left_B2_PIN);
    }

     if ((gpioA2& ENCODER_RIGHT_Encoder_Right_A2_PIN)==ENCODER_RIGHT_Encoder_Right_A2_PIN)
    {
        if (DL_GPIO_readPins(GPIOB , ENCODER_RIGHT_Encoder_Right_A2_PIN)) 
        {
            if(DL_GPIO_readPins(GPIOB , ENCODER_RIGHT_Encoder_Right_B2_PIN))
                Right_Count2++;     // 修正：与左编码器方向统一
            else
                Right_Count2--;
        }


        else
        {
            if(DL_GPIO_readPins(GPIOB , ENCODER_RIGHT_Encoder_Right_B2_PIN))
                Right_Count2--;
            else
                Right_Count2++;
        }
        
        DL_GPIO_clearInterruptStatus(GPIOB, ENCODER_RIGHT_Encoder_Right_A2_PIN);
    }

    if ((gpioB2 & ENCODER_RIGHT_Encoder_Right_B2_PIN)==ENCODER_RIGHT_Encoder_Right_B2_PIN)
    {
        if (DL_GPIO_readPins(GPIOB , ENCODER_RIGHT_Encoder_Right_B2_PIN)) 
        {
            if(DL_GPIO_readPins(GPIOB , ENCODER_RIGHT_Encoder_Right_A2_PIN))
                Right_Count2--;     // 修正：与左编码器方向统一
            else
                Right_Count2++;
        }


        else
        {
            if(DL_GPIO_readPins(GPIOB , ENCODER_RIGHT_Encoder_Right_A2_PIN))
                Right_Count2++;
            else
                Right_Count2--;
        }
        
        DL_GPIO_clearInterruptStatus(GPIOB, ENCODER_RIGHT_Encoder_Right_B2_PIN);
    }
    
    /* KEY4 检测（GPIOB 组，与编码器共享中断，使用消抖计数器防抖） */
    if (DL_GPIO_getEnabledInterruptStatus(KEY_KEY4_PORT, KEY_KEY4_PIN) & KEY_KEY4_PIN)
    {
        if (DL_GPIO_readPins(KEY_KEY4_PORT, KEY_KEY4_PIN) == 0)
        {
            if (key_state.key4_cnt == 0)
            {
                key_state.key4_pressed = 1;
                key_state.key4_cnt = 50;
            }
        }
        DL_GPIO_clearInterruptStatus(KEY_KEY4_PORT, KEY_KEY4_PIN);
    }

    /* KEY1/2/3 检测（GPIOA 组，与 GPIOB 共享 GROUP1 中断向量） */
    /* KEY1 检测（PA7，IMU 偏航角校零） */
    if (DL_GPIO_getEnabledInterruptStatus(KEY_KEY1_PORT, KEY_KEY1_PIN) & KEY_KEY1_PIN)
    {
        if (DL_GPIO_readPins(KEY_KEY1_PORT, KEY_KEY1_PIN) == 0)
        {
            if (key_state.key1_cnt == 0)
            {
                key_state.key1_pressed = 1;
                key_state.key1_cnt = 50;
            }
        }
        DL_GPIO_clearInterruptStatus(KEY_KEY1_PORT, KEY_KEY1_PIN);
    }

    /* KEY2 检测（PA30，循环切换控制模式） */
    if (DL_GPIO_getEnabledInterruptStatus(KEY_KEY2_PORT, KEY_KEY2_PIN) & KEY_KEY2_PIN)
    {
        if (DL_GPIO_readPins(KEY_KEY2_PORT, KEY_KEY2_PIN) == 0)
        {
            if (key_state.key2_cnt == 0)
            {
                key_state.key2_pressed = 1;
                key_state.key2_cnt = 50;
            }
        }
        DL_GPIO_clearInterruptStatus(KEY_KEY2_PORT, KEY_KEY2_PIN);
    }

    /* KEY3 检测（PA27，启停切换） */
    if (DL_GPIO_getEnabledInterruptStatus(KEY_KEY3_PORT, KEY_KEY3_PIN) & KEY_KEY3_PIN)
    {
        if (DL_GPIO_readPins(KEY_KEY3_PORT, KEY_KEY3_PIN) == 0)
        {
            if (key_state.key3_cnt == 0)
            {
                key_state.key3_pressed = 1;
                key_state.key3_cnt = 50;
            }
        }
        DL_GPIO_clearInterruptStatus(KEY_KEY3_PORT, KEY_KEY3_PIN);
    }
}

/*===========================================================================
 * GPIOA GROUP0 中断处理（本项目中未使用，GPIOA 的 KEY1/2/3 已合并到 GROUP1）
 *===========================================================================*/
void GROUP0_IRQHandler(void)
{
    /* GROUP0 对应 IRQ0（SYSCTL/WWDT/FLASHCTL/DEBUGSS），本项目中未使用 */
}

int32_t Encoder1_Get(void)//读取左前轮脉冲数
{
	int32_t Temp;
	Temp = Left_Count1;
	Left_Count1=0;
	return Temp;
}

//测量脉冲数
int32_t Encoder2_Get(void)//读取右前轮脉冲数
{
	int32_t Temp;
	Temp = Right_Count1;
	Right_Count1=0;
	return Temp;
}

int32_t Encoder3_Get(void)//读取左后轮脉冲数
{
	int32_t Temp;
	Temp = Left_Count2;
	Left_Count2=0;
	return Temp;
}

//测量脉冲数
int32_t Encoder4_Get(void)//读取右后轮脉冲数
{
	int32_t Temp;
	Temp = Right_Count2;
	Right_Count2=0;
	return Temp;
}