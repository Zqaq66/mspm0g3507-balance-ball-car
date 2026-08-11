/*===========================================================================
 * MSPM0G3507 智能巡线竞速小车
 * ============================ 接线引脚对照表 ============================

 *===========================================================================*/

#include "ti_msp_dl_config.h"
#include "task.h"
#include "timer.h"
#include "delay.h"
#include "usart.h"
#include "led.h"
#include "buzzer.h"
#include "key.h"
#include "app_motor.h"
#include "track_control.h" /* 八路灰度巡线控制 */
#include "imu_turn.h"       /* IMU 精准转向 (弧线+原地) */
#include "lcd.h"
#include "string.h"
#include "encoder_test.h"  /* 测试完毕, 已切换到 PID */
#include "imu_uart_driver.h" /* 六轴陀螺仪 UART 驱动 (UART0, PA1=RX, PA0=TX) */
#include "imu_test.h"
#include "tuner.h"

uint8_t Track_Data[8];


char show_buff[40];
uint16_t speed=0;
static uint8_t Track_TX_buff[7]={0xAA,0x55,0x00,0x01,0x09,0x0A,0x66};

uint32_t start_time=0;
uint32_t now_time=0;

enum { APP_MODE_IDLE=0, APP_MODE_NORMAL_TRACK, APP_MODE_STRAIGHT, APP_MODE_LAP };
static uint8_t app_mode = APP_MODE_IDLE;


void my_turn_done(uint8_t reason)
{
    if (reason == IMU_TURN_DONE_ARRIVED)
    {
        recv_flag   = 0;
        recv_length = 0;
        Track_Control_Init();
    }
}

void my_track_stop(uint8_t reason)
{
    app_mode = APP_MODE_IDLE;  // 停止巡线, 防止 Track_Line_Control 重新激活电机

    if (reason == TRACK_STOP_LOST_LINE)
    {
        // 丢线停车
    }
    else if (reason == TRACK_STOP_SHARP_TIMEOUT)
    {
        // 直角弯盲转超时停车
    }
    else if (reason == TRACK_STOP_MANUAL)
    {
        // 手动停车
    }
    else if (reason == TRACK_STOP_WIDE_LINE)
    {
        // 宽线检测停车
    }
    else if (reason == TRACK_STOP_YAW_LAP)
    {
        // yaw一周停车
    }
    else if (reason == TRACK_STOP_STRAIGHT_MODE)
    {
        // 直道模式停车
    }
    else if (reason == TRACK_STOP_LAP_MODE)
    {
        // 单圈模式停车
    }
}



void System_Init(void)
{
    SYSCFG_DL_init();
    USART_Init();


    Motor_Init();
    Encoder_Init();
	PID_Init();
	PID_SetDeadZone(70, 70);   /* 死区, 左右可不同, 转不起来就加大 */
    Track_Control_Init();       /* 巡线控制初始化 */
    StraightMode_Init();
    LapMode_Init();
    Tuner_Init();
    IMU_Init();                   /* 恢复 IMU 初始化 */

    NVIC_ClearPendingIRQ(TIMER_0_INST_INT_IRQN);
    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);
    DL_TimerG_startCounter(TIMER_0_INST);

	LCD_Init();
	LCD_Fill(0, 0, LCD_W, LCD_H, BLACK);

//	Encoder_Test_Init();

	IMU_Turn_Init();
	IMU_Turn_SetDoneCallback(my_turn_done);
	Track_SetStopCallback(my_track_stop);
	
	sprintf(show_buff,"----ZXQYYDS-----");
	LCD_ShowString(0, 0, (const u8 *)show_buff, WHITE, BLACK, 16, 0);
}

void APP_Task_1000ms(void)
{
	if(app_mode != APP_MODE_IDLE)
	{
		now_time=Get_Time();
		uint32_t t=now_time-start_time;
		
		sprintf(show_buff,"time=%d.%d   ",t/1000,t%1000);
		LCD_ShowString(0, 16, (const u8 *)show_buff, WHITE, BLACK, 16, 0);
	}
	


}

void APP_Task_100ms(void)
{
//	IMU_Test_Run();
//	Encoder_Test_Tick();
	DL_GPIO_togglePins(GPIOB,DL_GPIO_PIN_22);
}

void APP_Task_20ms(void)
{
    Key_Handle();
    IMU_Process();  /* 消费IMU环形缓冲, 解析传感器帧 */
    if (Tuner_IsActive()) {
        static uint8_t tuner_tick = 0;
        if (++tuner_tick >= 10) { tuner_tick = 0; Tuner_Display(); }
    }
}

void APP_Task_10ms(void)
{
	switch (app_mode) {
	case APP_MODE_NORMAL_TRACK:
		Track_Yaw_Tick();
		PID_Tick();

		{
		bool had_data = (recv_flag == 1);
		if (had_data) {
			uint8_t i;
			for (i = 0; i < 8; i++)
				Track_Data[i] = recv_buff[i + 2];
			recv_length = 0;
			recv_flag   = 0;
			IMU_Turn_FeedSensorData(Track_Data);
		}

		if (IMU_Turn_IsBusy()) {
			IMU_Turn_Tick();
			if (!had_data)
				USART_SendBuf(Track_TX_buff, 7);
		} else if (had_data) {
			Track_Line_Control(Track_Data, speed);
		} else {
			USART_SendBuf(Track_TX_buff, 7);
		}
		}
		break;

	case APP_MODE_STRAIGHT:
		StraightMode_Tick();
		PID_Tick();

		{
		bool had_data = (recv_flag == 1);
		if (had_data) {
			uint8_t i;
			for (i = 0; i < 8; i++)
				Track_Data[i] = recv_buff[i + 2];
			recv_length = 0;
			recv_flag   = 0;
			IMU_Turn_FeedSensorData(Track_Data);
		}

		if (IMU_Turn_IsBusy()) {
			IMU_Turn_Tick();
			if (!had_data)
				USART_SendBuf(Track_TX_buff, 7);
		} else if (had_data) {
			Track_Line_Control(Track_Data, StraightMode_GetSpeed());
			int16_t e = Track_Get_SteeringError();
			StraightMode_FeedError(e < 0 ? -e : e);
		} else {
			USART_SendBuf(Track_TX_buff, 7);
		}
		}
		break;

	case APP_MODE_LAP:
		LapMode_Tick();
		PID_Tick();

		{
		bool had_data = (recv_flag == 1);
		if (had_data) {
			uint8_t i;
			for (i = 0; i < 8; i++)
				Track_Data[i] = recv_buff[i + 2];
			recv_length = 0;
			recv_flag   = 0;
		}

		if (IMU_Turn_IsBusy()) {
			IMU_Turn_Tick();
			if (!had_data)
				USART_SendBuf(Track_TX_buff, 7);
		} else if (had_data) {
			if (LapMode_IsWideLineFrame(Track_Data))
				Motion_Car_Control(LapMode_GetSpeed(),
				                   -Track_Get_SteeringZ());  // 保持上一帧速度和转角
			else
				Track_Line_Control(Track_Data, LapMode_GetSpeed());
			LapMode_FeedSensor(Track_Data);
		} else {
			USART_SendBuf(Track_TX_buff, 7);
		}
		}
		break;

	default:
		PID_Stop();
		Motion_Stop();
		break;
	}
}

void APP_SysTick_Hook(void) { }

// 按键回调函数
void APP_Key_ShortPress_Hook(uint8_t key_id)
{
	if (Tuner_IsActive()) { Tuner_KeyPress(key_id); return; }
    if (key_id == KEY_ID_K1)
    {
        if (app_mode == APP_MODE_NORMAL_TRACK) {
            app_mode = APP_MODE_IDLE;
        } else {
            app_mode = APP_MODE_NORMAL_TRACK;
            speed = 300;
            Motion_Car_Control(speed, 0);
            
			
//			Track_SetSteeringGains(425, 500);                // PD转向增益(Q10), kp弯道转向力, kd抑制振荡
//			Track_SetStraightGains(300, 500);                // 直线段软增益(Q10), 抑制直线微振
//			Track_SetGainSwitchThreshold(80);                // 增益切换阈值(0~350), 自动派生过渡带 low=T/2 high=T*3/2
//			Track_SetGainTransitionBand(20, 160);            // 手动过渡带, |error|<low纯直线, low~high插值, >high纯弯道
//			Track_SetDFilterStrength(3);                     // D项低通滤波(0~8), 消传感器帧间抖动, 0=不滤波
//			
//			Track_SetDCurveAdaptive(true);                   // 弯道区D滤波自动降强, |error|>=high时强度-1
//			Track_SetCurveSpeedReduce(50);                   // 弯道最大降速比例(0~100%), |error|越大降速越多
//			Track_SetNoiseThreshold(30);                     // 传感器噪声阈值(0~255), 低于此值视为噪声
//			
//			Track_SetSharpTurnEnable(true);        			 // 直角弯特判开关
//			Track_SetSharpTurnParams(0, 0, 100, 250, 30);    // 直角弯: entry/active已废弃, exit_err=100, sharp_z=250, speed_pct=30
//			Track_SetSharpDetectThreshold(100);              // 直角弯检测阈值(0~255), 边缘连续>=3传感器超此值触发
//			
//			Track_SetWideLineStopEnable(true);              // 宽线检测停车开关
//			Track_SetWideLineParams(80, 3);                  // 宽线: 传感器阈值80, 最少3个传感器
			Track_SetWideLineMaskMs(2000);                   // 启动后2秒内屏蔽宽线
//			
//			Track_SetYawLapStopEnable(false);                 // yaw一周停车开关
//			Track_SetYawLapThreshold(355.0f);                // yaw累积阈值(度), 满此值触发停车
			
			
			Track_StartYawTracking();
			
            start_time = Get_Time();
        }
    }
	else if(key_id == KEY_ID_K2)
	{
        if (app_mode == APP_MODE_STRAIGHT) {
            StraightMode_Stop();
            app_mode = APP_MODE_IDLE;
        } else {
            app_mode = APP_MODE_STRAIGHT;
			
			
//			StraightMode_SetTargetSpeed(250);                       // 巡航速度 mm/s
//			StraightMode_SetAccelStep(2);                           // 每10ms加速增量 (≈300mm/s²)
//			StraightMode_SetDecelStep(2);                           // 每10ms减速减量 (≈500mm/s²)
//			StraightMode_SetMaxAccel(0.15f);                        // 最大加速度(g), 超标暂停加速
//			
//			StraightMode_SetCurveDetectMode(1);                     // 0=Track传感器 1=陀螺仪yaw
//			
//			StraightMode_SetCurveErrorThreshold(50);                // Track模式: |error|阈值
//			StraightMode_SetCurveConfirmTicks(3);                   // Track模式: 连续确认tick
//			
//			StraightMode_SetGyroAngleThreshold(5.0f);              // Gyro模式: yaw偏移阈值(度)
//			StraightMode_SetGyroAngleConfirmTicks(5);               // Gyro模式: 连续确认tick
//			
//			StraightMode_SetMonotonicCheck(false);					// 开启/关闭ERROR单调递增检查,两模式通用

			Track_SetWideLineStopEnable(false);                   // K2自己不依赖Track_Line_Control的宽线
			Track_SetWideLineMaskMs(2000);                       // 启动后2秒屏蔽宽线

			StraightMode_Start();
            start_time = Get_Time();
        }
	}
	else if(key_id == KEY_ID_K3)
	{
		if (app_mode == APP_MODE_LAP) {
			LapMode_Stop();
			app_mode = APP_MODE_IDLE;
		} else {
			app_mode = APP_MODE_LAP;
			
			
			
			
//			LapMode_SetTargetSpeed(200);          // 巡航速度 mm/s
//			LapMode_SetAccelStep(1);              // 每10ms加速增量 (≈300mm/s²)
//			LapMode_SetDecelStep(1);              // 每10ms减速减量 (≈800mm/s²)
//			LapMode_SetMaxAccel(0.15f);           // 最大加速度(g)
//			LapMode_SetYawThreshold(350.0f);      // yaw累积阈值(度)
//			LapMode_SetWideLineThreshold(80);     // 宽线传感器阈值
//			LapMode_SetWideLineMinCount(3);       // 宽线最少传感器数
			LapMode_SetWideMaskMs(2000);          // 启动后屏蔽宽线时间(ms)

			Track_SetWideLineStopEnable(false);   // 禁用Track_Line_Control内宽线急停, LapMode自己缓停

			LapMode_Start();
			start_time = Get_Time();
		}
	}

}
void APP_Key_LongPress_Hook(uint8_t key_id)
{
    /* 调参中: 长按退出 */
    if (Tuner_IsActive()) {
        uint8_t tm = Tuner_GetMode();
        if ((tm == TUNE_K1 && key_id == KEY_ID_K1) ||
            (tm == TUNE_K2 && key_id == KEY_ID_K2) ||
            (tm == TUNE_K3 && key_id == KEY_ID_K3) ||
            (tm == TUNE_K4 && key_id == KEY_ID_K4))
            Tuner_Exit();
        return;
    }

    /* 仅IDLE时可进入调参 */
    if (app_mode == APP_MODE_IDLE) {
        if (key_id == KEY_ID_K1)      Tuner_Enter(TUNE_K1);
        else if (key_id == KEY_ID_K2) Tuner_Enter(TUNE_K2);
        else if (key_id == KEY_ID_K3) Tuner_Enter(TUNE_K3);
        else if (key_id == KEY_ID_K4) Tuner_Enter(TUNE_K4);
        return;
    }

    /* 运行时: K1长按加速 */
    if (key_id == KEY_ID_K1 && app_mode == APP_MODE_NORMAL_TRACK)
    {
        speed += 200;
        Motion_Car_Control(speed, 0);
    }
}

int main(void)
{
    System_Init();

    while (1)
	{

		Scheduler_Run();




    }
}
