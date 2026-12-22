#include "uart7_cmd_rx.h"
#include "custom_controller.h"
#include "crc_ref.h"
#include "main.h"
#include "usart.h"

#include <string.h>

#define U7_RING_SIZE 256U
#define U7_FRAME_SIZE (CC_FRAME_OVERHEAD + CC_PAYLOAD_SIZE)

volatile uint32_t g_u7_cmd_rx_bytes;
volatile uint32_t g_u7_cmd_valid_count;
volatile uint32_t g_u7_cmd_crc_error_count;
volatile uint32_t g_u7_cmd_length_error_count;
volatile uint32_t g_u7_cmd_id_error_count;
volatile uint32_t g_u7_cmd_last_seq;
volatile uint32_t g_u7_cmd_last_rx_ms;
volatile float g_u7_cmd_last_joint[6];
volatile uint8_t g_u7_cmd_last_button[6];

static volatile uint8_t s_ring[U7_RING_SIZE];
static volatile uint16_t s_head;
static volatile uint16_t s_tail;
static uint8_t s_byte;

static uint8_t s_frame[U7_FRAME_SIZE];
static uint8_t s_len;

static volatile uint8_t s_ack_pending;
static volatile uint32_t s_ack_seq;
static volatile uint32_t s_ack_count;
static uint8_t s_payload_pending, s_payload_seq, s_payload_buttons[6];
static float s_payload_values[6];
static uint8_t s_payload_reply[U7_FRAME_SIZE], s_payload_tx[U7_FRAME_SIZE];
static uint8_t s_payload_reply_pending;

static void ring_reset_keep_last(uint8_t byte)
{
    s_len = 0U;
    if (byte == 0xA5U)
        s_frame[s_len++] = byte;
}

static void parse_byte(uint8_t byte)
{
    if (s_len == 0U)
    {
        if (byte != 0xA5U)
            return;
        s_frame[s_len++] = byte;
        return;
    }
    s_frame[s_len++] = byte;

    if (s_len < 3U)
        return;
    const uint16_t data_len = (uint16_t)(s_frame[1] | ((uint16_t)s_frame[2] << 8));
    if (data_len != CC_PAYLOAD_SIZE)
    {
        ++g_u7_cmd_length_error_count;
        ring_reset_keep_last(byte);
        return;
    }
    if (s_len < 5U)
        return;
    if (Verify_CRC8_Check_Sum(s_frame, 5U) == 0U)
    {
        ++g_u7_cmd_crc_error_count;
        ring_reset_keep_last(byte);
        return;
    }
    if (s_len < 7U)
        return;
    const uint16_t cmd_id = (uint16_t)(s_frame[5] | ((uint16_t)s_frame[6] << 8));
    if (cmd_id != CC_CMD_ID && cmd_id != 0x0303U)
    {
        ++g_u7_cmd_id_error_count;
        ring_reset_keep_last(byte);
        return;
    }
    if (s_len < U7_FRAME_SIZE)
        return;
    if (Verify_CRC16_Check_Sum(s_frame, U7_FRAME_SIZE) == 0U)
    {
        ++g_u7_cmd_crc_error_count;
        ring_reset_keep_last(byte);
        return;
    }

    if (cmd_id == 0x0303U)
    {
        memcpy(s_payload_values, &s_frame[7], sizeof(s_payload_values));
        memcpy(s_payload_buttons, &s_frame[31], sizeof(s_payload_buttons));
        s_payload_seq = s_frame[3];
        s_payload_pending = 1U;
        s_len = 0U;
        return;
    }

    for (uint8_t i = 0U; i < CC_JOINT_NUM; ++i)
    {
        float value;
        memcpy(&value, &s_frame[7U + 4U * i], sizeof(value));
        g_u7_cmd_last_joint[i] = value;
    }
    for (uint8_t i = 0U; i < CC_BUTTON_NUM; ++i)
        g_u7_cmd_last_button[i] = s_frame[7U + 4U * CC_JOINT_NUM + i];

    g_u7_cmd_last_seq = s_frame[3];
    g_u7_cmd_last_rx_ms = HAL_GetTick();
    ++g_u7_cmd_valid_count;

    s_ack_seq = s_frame[3];
    s_ack_count = g_u7_cmd_valid_count;
    s_ack_pending = 1U;
    s_len = 0U;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART7)
    {
        const uint16_t next = (uint16_t)((s_head + 1U) % U7_RING_SIZE);
        if (next != s_tail)
        {
            s_ring[s_head] = s_byte;
            s_head = next;
        }
        ++g_u7_cmd_rx_bytes;
        (void)HAL_UART_Receive_IT(&huart7, &s_byte, 1U);
    }
}

void Uart7CmdRxInit(void)
{
    s_head = 0U;
    s_tail = 0U;
    s_len = 0U;
    s_ack_pending = 0U;
    s_payload_pending = s_payload_reply_pending = 0U;
    g_u7_cmd_rx_bytes = 0U;
    g_u7_cmd_valid_count = 0U;
    g_u7_cmd_crc_error_count = 0U;
    g_u7_cmd_length_error_count = 0U;
    g_u7_cmd_id_error_count = 0U;
    g_u7_cmd_last_seq = 0U;
    g_u7_cmd_last_rx_ms = 0U;
    memset((void *)g_u7_cmd_last_joint, 0, sizeof(g_u7_cmd_last_joint));
    memset((void *)g_u7_cmd_last_button, 0, sizeof(g_u7_cmd_last_button));
    if (huart7.RxState == HAL_UART_STATE_READY)
        (void)HAL_UART_Receive_IT(&huart7, &s_byte, 1U);
}

void Uart7CmdRxService(void)
{
    if (huart7.RxState == HAL_UART_STATE_READY)
        (void)HAL_UART_Receive_IT(&huart7, &s_byte, 1U);

    while (s_tail != s_head)
    {
        const uint8_t byte = s_ring[s_tail];
        s_tail = (uint16_t)((s_tail + 1U) % U7_RING_SIZE);
        parse_byte(byte);
    }
}

uint8_t Uart7CmdRxTakeAck(uint32_t *seq, uint32_t *count)
{
    uint8_t pending;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    pending = s_ack_pending;
    if (pending)
    {
        if (seq != 0) *seq = s_ack_seq;
        if (count != 0) *count = s_ack_count;
        s_ack_pending = 0U;
    }
    if (primask == 0U)
        __enable_irq();
    return pending;
}

uint8_t Uart7PayloadTake(uint8_t *seq, float values[6], uint8_t buttons[6])
{
    if (!s_payload_pending) return 0U;
    *seq = s_payload_seq;
    memcpy(values, s_payload_values, sizeof(s_payload_values));
    memcpy(buttons, s_payload_buttons, sizeof(s_payload_buttons));
    s_payload_pending = 0U;
    return 1U;
}

void Uart7PayloadReply(uint8_t seq, const float values[6], const uint8_t buttons[6])
{
    memset(s_payload_reply, 0, sizeof(s_payload_reply));
    s_payload_reply[0] = 0xA5U;
    s_payload_reply[1] = CC_PAYLOAD_SIZE;
    s_payload_reply[3] = seq;
    Append_CRC8_Check_Sum(s_payload_reply, 5U);
    s_payload_reply[5] = 0x04U; s_payload_reply[6] = 0x03U;
    memcpy(&s_payload_reply[7], values, 24U);
    memcpy(&s_payload_reply[31], buttons, 6U);
    Append_CRC16_Check_Sum(s_payload_reply, sizeof(s_payload_reply));
    s_payload_reply_pending = 1U;
}

uint8_t Uart7PayloadTransmit(void)
{
    if (!s_payload_reply_pending || huart7.gState != HAL_UART_STATE_READY) return 0U;
    memcpy(s_payload_tx, s_payload_reply, sizeof(s_payload_tx));
    if (HAL_UART_Transmit_IT(&huart7, s_payload_tx, sizeof(s_payload_tx)) != HAL_OK) return 0U;
    s_payload_reply_pending = 0U;
    return 1U;
}
