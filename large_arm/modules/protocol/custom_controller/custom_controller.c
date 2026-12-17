#include "custom_controller.h"
#include "crc_ref.h"
#include <string.h>

/* 与上位机 0x0302 载荷逐字节对应：6 × float + 6 × uint8 */
typedef struct
{
    float num;
} __attribute__((packed)) CC_Float_t;

typedef struct
{
    CC_Float_t target[CC_JOINT_NUM];
    uint8_t button[CC_BUTTON_NUM];
} __attribute__((packed)) CC_Payload_t;

_Static_assert(sizeof(CC_Payload_t) == CC_PAYLOAD_SIZE, "0x0302 payload must be 30 bytes");

static USARTInstance *s_cc_usart;
static volatile uint32_t s_seq;
static volatile uint32_t s_valid_count;
static volatile uint32_t s_crc_error_count;
static volatile uint32_t s_length_error_count;
static volatile uint32_t s_id_error_count;

/* 双缓冲：中断写非活动区，任务读活动区，避免读到半帧 */
static CC_Cmd_s s_cmd_buffer[2];
static volatile uint8_t s_active;

static void CC_RxCallback(void)
{
    if (s_cc_usart == NULL)
        return;

    const uint8_t *buf = s_cc_usart->recv_buff;
    const uint16_t len = s_cc_usart->recv_len;

    if (len < CC_FRAME_OVERHEAD)
    {
        s_length_error_count++;
        return;
    }

    if (buf[0] != 0xA5U)
        return; // 不是本协议帧，不计入错误，避免干扰其他数据

    const uint16_t data_len = (uint16_t)(buf[1] | ((uint16_t)buf[2] << 8));
    const uint32_t frame_len = (uint32_t)data_len + CC_FRAME_OVERHEAD;

    if ((data_len != CC_PAYLOAD_SIZE) || (frame_len > len) || (frame_len > CC_RX_BUFF_SIZE))
    {
        s_length_error_count++;
        return;
    }

    if (Verify_CRC8_Check_Sum((uint8_t *)buf, 5U) == 0U)
    {
        s_crc_error_count++;
        return;
    }

    if (Verify_CRC16_Check_Sum((uint8_t *)buf, frame_len) == 0U)
    {
        s_crc_error_count++;
        return;
    }

    const uint16_t cmd_id = (uint16_t)(buf[5] | ((uint16_t)buf[6] << 8));
    if (cmd_id != CC_CMD_ID)
    {
        s_id_error_count++;
        return;
    }

    CC_Payload_t payload;
    memcpy(&payload, buf + 7, CC_PAYLOAD_SIZE);

    CC_Cmd_s cmd;
    for (uint8_t i = 0U; i < CC_JOINT_NUM; i++)
        cmd.joint[i] = payload.target[i].num;
    for (uint8_t i = 0U; i < CC_BUTTON_NUM; i++)
        cmd.button[i] = payload.button[i];

    s_cmd_buffer[s_active ^ 1U] = cmd;
    s_active ^= 1U;
    s_seq++;
    s_valid_count++;
}

void CC_Init(UART_HandleTypeDef *huart)
{
    USART_Init_Config_s config = {
        .recv_buff_size = CC_RX_BUFF_SIZE,
        .usart_handle = huart,
        .module_callback = CC_RxCallback,
    };
    s_cc_usart = USARTRegister(&config);
}

uint32_t CC_GetSeq(void)
{
    return s_seq;
}

uint8_t CC_GetLatest(CC_Cmd_s *out)
{
    if (out == NULL || s_seq == 0U)
        return 0U;

    const uint8_t idx = s_active;
    *out = s_cmd_buffer[idx];
    return 1U;
}

uint32_t CC_GetValidCount(void)
{
    return s_valid_count;
}

uint32_t CC_GetCrcErrorCount(void)
{
    return s_crc_error_count;
}

uint32_t CC_GetLengthErrorCount(void)
{
    return s_length_error_count;
}

uint32_t CC_GetIdErrorCount(void)
{
    return s_id_error_count;
}
