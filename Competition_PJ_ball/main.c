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
#include "imu_uart_driver.h" /* 六轴陀螺仪 UART 驱动 (UART1, PA9=RX, PA8=TX) */
#include "camera_uart.h"      /* K230 视觉模块 UART 驱动 (UART0, PA1=RX, PA0=TX) */
#include "camera_test.h"      /* K230 视觉模块 LCD 测试显示 */
#include "emm_v5.h"           /* Emm_V5 步进电机闭环驱动 (UART3, PA13=RX, PA14=TX) */
#include "stepper_test.h"     /* 步进电机 LCD 测试显示 */
#include "imu_test.h"
#include "tuner.h"
#include "ball_control.h"    /* 球杆平衡控制 */

uint8_t Track_Data[8];


char show_buff[20];
uint16_t speed=0;
static uint8_t Track_TX_buff[7]={0xAA,0x55,0x00,0x01,0x09,0x0A,0x66};

uint32_t start_time=0;
uint32_t now_time=0;

enum { APP_MODE_IDLE=0, APP_MODE_NORMAL_TRACK, APP_MODE_STRAIGHT, APP_MODE_LAP, APP_MODE_BALL };
static uint8_t app_mode = APP_MODE_IDLE;

/* 球平衡状态 */
static uint8_t  ball_initialized = 0;
static float    ball_accel_zero_g = 0.0f;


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
    Camera_Init();                /* K230 视觉模块: 使能 UART0 RX 中断 */
    Stepper_Init();               /* 步进电机: 使能 UART3 RX 中断 */
    BallControl_Init();           /* 球平衡控制: 加载默认参数 */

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
	sprintf(show_buff,"T:0.000s  ");
	LCD_ShowString(0, 16, (const u8 *)show_buff, WHITE, BLACK, 16, 0);
}

void APP_Task_1000ms(void)
{
	if(app_mode != APP_MODE_IDLE)
	{
		now_time=Get_Time();
		uint32_t t=now_time-start_time;
		
		sprintf(show_buff,"T:%d.%ds  ",t/1000,t%1000);
		LCD_ShowString(0, 16, (const u8 *)show_buff, WHITE, BLACK, 16, 0);
	}
	


}

void APP_Task_100ms(void)
{
//	IMU_Test_Run();
//	Encoder_Test_Tick();
//	Camera_Test_Run();   /* K230 视觉测试: LCD 显示钢球数据 */
//	Stepper_Test_Run();  /* 步进电机测试: LCD 显示通信状态 */

	/* 球平衡: LCD 只显示状态 */
	if (app_mode == APP_MODE_BALL) {
		const BallState_t *s = BallControl_GetState();
		uint8_t y = 112;

		if (s->enabled) {
			LCD_ShowString(0, y, (u8*)"BALL:ON ", WHITE, BLACK, 16, 0);
		} else {
			LCD_ShowString(0, y, (u8*)"BALL:OFF", WHITE, BLACK, 16, 0);
		}
		/* 定期清步进 FIFO */
		stepper_uart_getCmd();
	}

	DL_GPIO_togglePins(GPIOB,DL_GPIO_PIN_22);
}

void APP_Task_20ms(void)
{
    Key_Handle();
    IMU_Process();  /* 消费IMU环形缓冲, 解析传感器帧 */

    /* 球平衡模式: 未初始化时记录加速度零偏 */
    if (app_mode == APP_MODE_BALL && !ball_initialized) {
        float accel[3];
        if (IMU_GetAccelerometer(accel) == 0) {
            ball_accel_zero_g = accel[1];  /* Y轴 = 小车前进方向 */
            ball_initialized = 1;
        }
    }

    if (Tuner_IsActive()) {
        static uint8_t tuner_tick = 0;
        if (++tuner_tick >= 10) { tuner_tick = 0; Tuner_Display(); }
    }
}

void APP_Task_10ms(void)
{
	Camera_Process();    /* 消费 K230 视觉模块串口帧, 更新钢球数据缓存 */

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

	case APP_MODE_BALL:
			{
			camera_ball_data_t ball;
			float accel[3];
			int16_t accel_y_mg;

			if (!ball_initialized) break;

			/* ===== 前馈: 每 10ms 必跑, 与 K230 解耦 ===== */
			if (IMU_GetAccelerometer(accel) == 0) {
				accel_y_mg = (int16_t)((accel[1] - ball_accel_zero_g) * 1000.0f);
			} else {
				accel_y_mg = 0;
			}
			BallControl_UpdateFeedforward(accel_y_mg);

			/* ===== 反馈: K230 来新帧才跑 ===== */
			{
			static uint8_t ball_was_lost = 0;

			if (Camera_GetBallData(&ball) == 0 && ball.x != -1) {
				static int16_t last_offset = 0x7FFF;
				static uint32_t last_frame_ms = 0;

				ball_was_lost = 0;

				if (ball.offset_mm != last_offset) {
					uint32_t now = Get_Time();
					uint32_t dt;
					dt = (last_offset != 0x7FFF) ? (now - last_frame_ms) : 33;
					if (dt > 150) dt = 33;
					last_frame_ms = now;
					last_offset = ball.offset_mm;

					BallControl_UpdateFeedback(ball.offset_mm, dt);
				}
			} else if (Camera_GetBallData(&ball) == 0 && ball.x == -1) {
				if (!ball_was_lost) {
					Emm_V5_Stop_Now(BALL_MOTOR_ADDR, 0);
					ball_was_lost = 1;
				}
			}

			/* 发命令: Pos_Control 绝对位置, 每条自含 raF=1 */
			if (BallControl_IsEnabled() && !ball_was_lost) {
				BallControl_SendCommand();
			}
			}
			}
			break;

	default:
		PID_Stop();
		Motion_Stop();
		if (BallControl_IsEnabled()) {
			BallControl_Enable(0);
			ball_initialized = 0;
		}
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
			Track_SetWideLineStopEnable(true);               // K1需要宽线急停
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
	else if(key_id == KEY_ID_K4)
	{
		if (app_mode == APP_MODE_BALL) {
			/* 退出球平衡模式 */
			BallControl_Enable(0);
			ball_initialized = 0;
			app_mode = APP_MODE_IDLE;
		} else {
			/* 停止其他运行中模式 */
			if (app_mode != APP_MODE_IDLE) {
				PID_Stop();
				Motion_Stop();
			}
			/* 进入球平衡: Enable 已含停转→使能→零点→清PID */
			app_mode = APP_MODE_BALL;
			ball_initialized = 0;
			BallControl_Enable(1);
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
