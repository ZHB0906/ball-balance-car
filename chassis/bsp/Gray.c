#include "ti_msp_dl_config.h"
#include "Gray.h"
#include "motor.h"

uint32_t State = 0X0000;
uint8_t  gray_val[8] = {0};  /* 每路独立值 */

void Sensor_GetState(void)
{
    /* State 位映射：bit7=Gray8, bit6=Gray7, bit5=Gray6, bit4=Gray5,
       bit3=Gray4, bit2=Gray3, bit1=Gray2, bit0=Gray1
       DL_GPIO_readPins 返回引脚掩码值（非 0/1），
       必须用 !=0 先转为 0/1 再移位，否则 bit 位置会偏移错误。 */

    /* 读取每路独立值
     * @note  传感器：黑线=低电平(0), 白底=高电平(1)
     *        因此用 ==0U 判断黑线（检测到黑线时 gray_val=1） */
    gray_val[0] = (DL_GPIO_readPins(Gray_Gray1_PORT, Gray_Gray1_PIN) == 0U) ? 1U : 0U;
    gray_val[1] = (DL_GPIO_readPins(Gray_Gray2_PORT, Gray_Gray2_PIN) == 0U) ? 1U : 0U;
    gray_val[2] = (DL_GPIO_readPins(Gray_Gray3_PORT, Gray_Gray3_PIN) == 0U) ? 1U : 0U;
    gray_val[3] = (DL_GPIO_readPins(Gray_Gray4_PORT, Gray_Gray4_PIN) == 0U) ? 1U : 0U;
    gray_val[4] = (DL_GPIO_readPins(Gray_Gray5_PORT, Gray_Gray5_PIN) == 0U) ? 1U : 0U;
    gray_val[5] = (DL_GPIO_readPins(Gray_Gray6_PORT, Gray_Gray6_PIN) == 0U) ? 1U : 0U;
    gray_val[6] = (DL_GPIO_readPins(Gray_Gray7_PORT, Gray_Gray7_PIN) == 0U) ? 1U : 0U;
    gray_val[7] = (DL_GPIO_readPins(Gray_Gray8_PORT, Gray_Gray8_PIN) == 0U) ? 1U : 0U;

    /* 组合成 State 位掩码 */
    State =  (uint32_t)gray_val[0] << 0;
    State |= (uint32_t)gray_val[1] << 1;
    State |= (uint32_t)gray_val[2] << 2;
    State |= (uint32_t)gray_val[3] << 3;
    State |= (uint32_t)gray_val[4] << 4;
    State |= (uint32_t)gray_val[5] << 5;
    State |= (uint32_t)gray_val[6] << 6;
    State |= (uint32_t)gray_val[7] << 7;
}


void Get_Grayspeed(void)
{	
	/* 直接用 gray_val[] 判断，语义清晰且无优先级陷阱 */
	if (gray_val[3])  motor.gray_speed = 0;    /* Gray4 */
	if (gray_val[1])  motor.gray_speed = 0;    /* Gray2 */
	if (gray_val[0])  motor.gray_speed = 0;    /* Gray1 最右边 */
	if (gray_val[4])  motor.gray_speed = 2;    /* Gray5 */
	if (gray_val[5])  motor.gray_speed = 10;   /* Gray6 */
	if (gray_val[6])  motor.gray_speed = 12;   /* Gray7 */
	if (gray_val[2])  motor.gray_speed = -12;  /* Gray3 */
}