/*===========================================================================
 * 编码器测试程序 - 接口
 *===========================================================================*/

#ifndef __ENCODER_TEST_H__
#define __ENCODER_TEST_H__

#include "encoder.h"

/* 编码器测试数据结构 */
typedef struct {
    int          count;       /* 当前计数值 */
    int          total;       /* 累计总脉冲数（绝对值） */
    ENCODER_DIR  dir;         /* 方向 */
    uint8_t      active;      /* 是否有脉冲信号（1=有信号） */
} EncoderTestData;

/* 初始化测试（显示标题框架） */
void Encoder_Test_Init(void);

/* 测试主函数：读取编码器、刷新 LCD 显示、串口输出
   调用频率: 建议 100ms */
void Encoder_Test_Tick(void);

/* 复位测试数据（计数清零） */
void Encoder_Test_Reset(void);

/* 获取测试数据（供其他模块读取） */
const EncoderTestData* Encoder_Test_GetData_L(void);
const EncoderTestData* Encoder_Test_GetData_R(void);

#endif /* __ENCODER_TEST_H__ */
