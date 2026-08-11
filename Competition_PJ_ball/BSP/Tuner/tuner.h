/*===========================================================================
 * 按键快捷调参模块
 *===========================================================================*/
#ifndef __TUNER_H__
#define __TUNER_H__

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { TUNE_NONE=0, TUNE_K1, TUNE_K2, TUNE_K3, TUNE_K4 };

void Tuner_Init(void);
void Tuner_Enter(uint8_t mode);           /* 进入, 仅IDLE时可调用 */
void Tuner_Exit(void);                    /* 校验+退出 */
bool Tuner_IsActive(void);
uint8_t Tuner_GetMode(void);              /* 返回当前调参模式 TUNE_K1/K2/K3/K4 */
void Tuner_KeyPress(uint8_t key_id);      /* 调参界面内按键处理 */
void Tuner_Display(void);                 /* 刷新LCD */

#ifdef __cplusplus
}
#endif

#endif
