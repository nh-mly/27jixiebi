#include "uart7_cmd_rx.h"
#include "usart.h"
#include "crc_ref.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

UART_HandleTypeDef huart7 = {UART7, HAL_UART_STATE_READY, HAL_UART_STATE_READY};
static uint8_t *receive_byte;
static uint8_t transmitted[39];
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart);
uint32_t HAL_GetTick(void) { return 1234; }
int HAL_UART_Receive_IT(UART_HandleTypeDef *uart, uint8_t *buffer, uint16_t size)
{
    (void)uart; assert(size == 1); receive_byte = buffer; return HAL_OK;
}
int HAL_UART_Transmit_IT(UART_HandleTypeDef *uart, uint8_t *buffer, uint16_t size)
{
    (void)uart; assert(size == 39); memcpy(transmitted, buffer, 39); return HAL_OK;
}

static void feed(const uint8_t *p)
{
    for (unsigned i = 0; i < 39; ++i)
    {
        *receive_byte = p[i];
        HAL_UART_RxCpltCallback(&huart7);
    }
    Uart7CmdRxService();
}

int main(void)
{
    uint8_t input[39]; unsigned byte;
    for (unsigned i = 0; i < 39; ++i)
    {
        assert(scanf("%2x", &byte) == 1);
        input[i] = (uint8_t)byte;
    }
    Uart7CmdRxInit();
    uint8_t broken[39]; memcpy(broken, input, 39); broken[38] ^= 1;
    feed(broken);
    uint8_t seq, buttons[6]; float values[6];
    assert(!Uart7PayloadTake(&seq, values, buttons));
    assert(g_u7_cmd_crc_error_count != 0U);
    feed(input);
    assert(Uart7PayloadTake(&seq, values, buttons));
    assert(!Uart7PayloadTake(&seq, values, buttons));
    assert(seq == input[3] && buttons[5] == 0xB2U);
    assert(g_u7_cmd_valid_count == 0U); /* configuration never becomes a motion target */
    Uart7PayloadReply(seq, values, buttons);
    assert(Uart7PayloadTransmit());
    assert(!Uart7PayloadTransmit());
    assert(Verify_CRC8_Check_Sum(transmitted, 5));
    assert(Verify_CRC16_Check_Sum(transmitted, 39));
    assert(transmitted[5] == 4 && transmitted[6] == 3);
    assert(memcmp(&transmitted[7], &input[7], 30) == 0);
    for (unsigned i = 0; i < 39; ++i) printf("%02x", transmitted[i]);
    puts("");
    input[5] = 2; /* legacy 0x0302 remains on its own path */
    Append_CRC16_Check_Sum(input, 39);
    feed(input);
    assert(g_u7_cmd_valid_count == 1U && g_u7_cmd_last_rx_ms == 1234U);
    assert(!Uart7PayloadTake(&seq, values, buttons));
    return 0;
}
