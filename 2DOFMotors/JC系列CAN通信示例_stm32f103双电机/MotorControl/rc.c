
#include "rc.h"


//PA6/PA7做为捕获输入接口，接遥控接收模块的3和4通道
/***************************************************************************/
uint32_t TIM3CH1_CAPTURE_STA=0;
uint32_t TIM3CH2_CAPTURE_STA=0;
uint16_t ch1_val1,ch1_val2;
uint16_t ch2_val1,ch2_val2;
int16_t  ch1_capture_val;
int16_t  ch2_capture_val;
/***************************************************************************/
void TIM3_Cap_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
	TIM_ICInitTypeDef TIM_ICInitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE); 
	
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6|GPIO_Pin_7;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPD;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	GPIO_ResetBits(GPIOA, GPIO_Pin_6|GPIO_Pin_7);  //下拉
	
	TIM_TimeBaseStructure.TIM_Period = 0xFFFF; //设定计数器自动重装值
	TIM_TimeBaseStructure.TIM_Prescaler =72-1; //预分频器
	TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1; // TDTS = Tck_tim
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up; //TIM 向上计数模式
	TIM_TimeBaseInit(TIM3, &TIM_TimeBaseStructure); //初始化 TIMx
	
	TIM_ICInitStructure.TIM_Channel = TIM_Channel_1; //选择输入端 IC1 映射到 TI1 上
	TIM_ICInitStructure.TIM_ICPolarity = TIM_ICPolarity_Rising;  //上升沿捕获
	TIM_ICInitStructure.TIM_ICSelection = TIM_ICSelection_DirectTI; //映射到 TI1 上
	TIM_ICInitStructure.TIM_ICPrescaler = TIM_ICPSC_DIV1; //配置输入分频,不分频
	TIM_ICInitStructure.TIM_ICFilter = 0x00; //IC1F=0000 配置输入滤波器 不滤波
	TIM_ICInit(TIM3, &TIM_ICInitStructure); //初始化 TIM3 输入捕获通道 1
	
	TIM_ICInitStructure.TIM_Channel = TIM_Channel_2;
	TIM_ICInit(TIM3, &TIM_ICInitStructure); 
	
	NVIC_InitStructure.NVIC_IRQChannel = TIM3_IRQn; //TIM3 中断
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
	
	TIM_ITConfig(TIM3, TIM_IT_CC1|TIM_IT_CC2, ENABLE);//允许更新中断捕获中断
	TIM_Cmd(TIM3, ENABLE ); 
}
/***************************************************************************/
void TIM3_IRQHandler(void)
{
	if(TIM_GetITStatus(TIM3, TIM_IT_CC1) != RESET)   //发生捕获事件
	{
		if(TIM3CH1_CAPTURE_STA==0) //捕获上升沿
		{
			TIM3CH1_CAPTURE_STA=1;
			ch1_val1=TIM_GetCapture1(TIM3);
			TIM_OC1PolarityConfig(TIM3,TIM_ICPolarity_Falling); //设置为下降沿捕获
		}
		else //捕获下降沿
		{
			TIM3CH1_CAPTURE_STA=0;  //清空
			ch1_val2=TIM_GetCapture1(TIM3);
			TIM_OC1PolarityConfig(TIM3,TIM_ICPolarity_Rising); //设置为上升沿捕获
			
			if(ch1_val2>ch1_val1)ch1_capture_val=ch1_val2-ch1_val1;
			else
				ch1_capture_val=0xFFFF-ch1_val1+ch1_val2;
			
			if(ch1_capture_val<1000)ch1_capture_val=1000;  //先改这一路PWM，等测试确定可以后再修改下面一路20251016
			if(ch1_capture_val>2000)ch1_capture_val=2000;
			ch1_capture_val -= 1000;
		}
	}
	
	if(TIM_GetITStatus(TIM3, TIM_IT_CC2) != RESET)   //发生捕获事件
	{
		if(TIM3CH2_CAPTURE_STA==0) //捕获上升沿
		{
			TIM3CH2_CAPTURE_STA=1;
			ch2_val1=TIM_GetCapture2(TIM3);
			TIM_OC2PolarityConfig(TIM3,TIM_ICPolarity_Falling); //设置为下降沿捕获
		}
		else //捕获下降沿
		{
			TIM3CH2_CAPTURE_STA=0;  //清空
			ch2_val2=TIM_GetCapture2(TIM3);
			TIM_OC2PolarityConfig(TIM3,TIM_ICPolarity_Rising); //设置为上升沿捕获
			
			if(ch2_val2>ch2_val1)ch2_capture_val=ch2_val2-ch2_val1;
			else
				ch2_capture_val=0xFFFF-ch2_val1+ch2_val2;
			
			if((ch2_capture_val > 1000) && (ch2_capture_val < 2000))
			{
				ch2_capture_val -= 1000;
			}
			else  ch2_capture_val=0;
		}
	}
	
	TIM_ClearITPendingBit(TIM3, TIM_IT_CC1|TIM_IT_CC2); //清除中断标志位
}
/***************************************************************************/
float RCSmooth1,RCSmooth2;
float step1,step2;

void Get_RC_Step(void)
{
	if(ch1_capture_val != 0)
	{
		RCSmooth1 = (RCSmooth1 *99 + (ch1_capture_val-500))/100;
		if((RCSmooth1 > DEAD_ZONE) || (RCSmooth1 < -DEAD_ZONE))
		{
			step1 = RCSmooth1 * 0.05f;
		}
		else  step1=0;
	}
	else  step1=0;
	
	if(ch2_capture_val != 0)
	{
		RCSmooth2 = (RCSmooth2 *99 + (ch2_capture_val-500))/100;
		if((RCSmooth2 > DEAD_ZONE) || (RCSmooth2 < -DEAD_ZONE))
		{
			step2 = RCSmooth2 * 0.05f;
		}
		else  step2=0;
	}
	else  step2=0;
}
/***************************************************************************/


