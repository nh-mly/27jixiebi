#include "arm_telemetry.h"
#include "arm_link.h"
#include "uart7_cmd_rx.h"
#include "main.h"
#include "usart.h"

#define TELEMETRY_PERIOD_MS 50U

static arm_link_t s_link;
static uint8_t s_frame[ARM_LINK_FRAME_SIZE];
static uint8_t s_ack[64];
extern volatile uint8_t g_u7_align_state;
static uint8_t s_ready;
static uint8_t s_sent_once;
static uint32_t s_last_ms;

static uint16_t append_text(uint8_t *dst, uint16_t pos, const char *text)
{
    while (*text)
        dst[pos++] = (uint8_t)*text++;
    return pos;
}

static uint16_t append_u32(uint8_t *dst, uint16_t pos, uint32_t value)
{
    char digits[10];
    uint8_t n = 0U;
    do
    {
        digits[n++] = (char)('0' + (value % 10U));
        value /= 10U;
    } while (value != 0U && n < sizeof(digits));
    while (n > 0U)
        dst[pos++] = (uint8_t)digits[--n];
    return pos;
}

static uint32_t make_boot_id(void)
{
    /* Prefer the hardware RNG; fall back to UID and timer state if it is not ready. */
    RCC->D2CCIP2R &= ~RCC_D2CCIP2R_RNGSEL;
    RCC->AHB2ENR |= RCC_AHB2ENR_RNGEN;
    (void)RCC->AHB2ENR;
    RNG->CR |= RNG_CR_RNGEN;
    uint32_t id = 0U;
    for (uint32_t i = 0U; i < 200000U && id == 0U; ++i)
    {
        if (RNG->SR & RNG_SR_DRDY)
            id = RNG->DR;
    }
    RNG->CR &= ~RNG_CR_RNGEN;
    if (id == 0U)
    {
        id = HAL_GetUIDw0() ^ HAL_GetUIDw1() ^ HAL_GetUIDw2() ^
             SysTick->VAL ^ (HAL_GetTick() + 1U);
    }
    return id ? id : 1U;
}

void ArmTelemetryInit(void)
{
    s_ready = arm_link_init(&s_link, make_boot_id(), 0x3fU) ? 1U : 0U;
    s_sent_once = 0U;
}

void ArmTelemetryPoll(uint32_t now_ms, const float actual_rad[6],
                      uint8_t valid_mask, uint8_t fault_code)
{
    Uart7CmdRxService();
    if (huart7.gState != HAL_UART_STATE_READY)
        return;

    uint32_t seq = 0U;
    uint32_t count = 0U;
    if (Uart7CmdRxTakeAck(&seq, &count))
    {
        uint16_t n = append_text(s_ack, 0U, "CMD7_OK seq=");
        n = append_u32(s_ack, n, seq);
        n = append_text(s_ack, n, " count=");
        n = append_u32(s_ack, n, count);
        n = append_text(s_ack, n, " align=");
        n = append_u32(s_ack, n, g_u7_align_state);
        n = append_text(s_ack, n, "\r\n");
        if (HAL_UART_Transmit_IT(&huart7, s_ack, n) == HAL_OK)
            return;
    }

    if (!s_ready || actual_rad == 0)
        return;
    if (s_sent_once && (uint32_t)(now_ms - s_last_ms) < TELEMETRY_PERIOD_MS)
        return;

    arm_link_feedback(&s_link, now_ms, actual_rad, valid_mask, fault_code, s_frame);
    if (HAL_UART_Transmit_IT(&huart7, s_frame, ARM_LINK_FRAME_SIZE) == HAL_OK)
    {
        s_last_ms = now_ms;
        s_sent_once = 1U;
    }
}
