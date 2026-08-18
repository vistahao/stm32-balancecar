#ifndef __PWM_H
#define __PWM_H

#include <stdint.h>   // 添加这一行，引入 uint16_t 类型定义
void PWM_Init(void);
void PWM_SetCompare1(uint16_t Compare);
void PWM_SetCompare2(uint16_t Compare);

#endif
