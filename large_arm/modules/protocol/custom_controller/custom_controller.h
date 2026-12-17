#ifndef CUSTOM_CONTROLLER_H
#define CUSTOM_CONTROLLER_H

#include <stdint.h>
#include "bsp_usart.h"

#define CC_CMD_ID          0x0302U
#define CC_JOINT_NUM       6U
#define CC_BUTTON_NUM      6U
#define CC_PAYLOAD_SIZE    30U
#define CC_FRAME_OVERHEAD  9U   // SOF(1) + Len(2) + Seq(1) + CRC8(1) + CmdId(2) + CRC16(2)
#define CC_RX_BUFF_SIZE    64U

typedef struct
{
    float joint[CC_JOINT_NUM];
    uint8_t button[CC_BUTTON_NUM];
} CC_Cmd_s;

/* 注册 USART1 并开始 DMA+IDLE 接收 */
void CC_Init(UART_HandleTypeDef *huart);

/* 只统计通过长度/CRC/命令号校验的帧 */
uint32_t CC_GetSeq(void);

/* 拷贝最近一帧有效指令；返回 0 表示还没有收到过有效帧 */
uint8_t CC_GetLatest(CC_Cmd_s *out);

uint32_t CC_GetValidCount(void);
uint32_t CC_GetCrcErrorCount(void);
uint32_t CC_GetLengthErrorCount(void);
uint32_t CC_GetIdErrorCount(void);

#endif // CUSTOM_CONTROLLER_H
