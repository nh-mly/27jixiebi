/* Standalone STM32H723VG UART7 echo test. No RTOS, CAN or arm initialization.
 * Every received byte is echoed back. A heartbeat is sent while the line is idle.
 * Use with the upper-computer `--echo` mode to check both serial directions. */
#include "stm32h723xx.h"

static volatile uint32_t milliseconds;
volatile uint32_t uart7_rx_count;
volatile uint32_t uart7_tx_count;
volatile uint8_t uart7_last_rx;

void _init(void) {}

void SysTick_Handler(void) { ++milliseconds; }

static void uart7_init(void)
{
    /* SystemInit leaves HSI, HCLK and PCLK1 at 64 MHz, no PLL. */
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOEEN;
    RCC->APB1LENR |= RCC_APB1LENR_UART7EN;
    (void)RCC->APB1LENR;
    /* PE7 = UART7_RX, PE8 = UART7_TX, both AF7. */
    GPIOE->AFR[0] = (GPIOE->AFR[0] & ~0xf0000000u) | 0x70000000u;
    GPIOE->AFR[1] = (GPIOE->AFR[1] & ~0xfu) | 0x7u;
    GPIOE->PUPDR = (GPIOE->PUPDR & ~((0x3u << 14) | (0x3u << 16))) | (0x1u << 14);
    GPIOE->MODER = (GPIOE->MODER & ~((0x3u << 14) | (0x3u << 16)))
                 | (0x2u << 14) | (0x2u << 16);
    UART7->BRR = (64000000u + 57600u) / 115200u;
    UART7->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

static void uart7_putc(uint8_t byte)
{
    while (!(UART7->ISR & USART_ISR_TXE_TXFNF)) {}
    UART7->TDR = byte;
    ++uart7_tx_count;
}

static void uart7_puts(const char *text)
{
    while (*text) uart7_putc((uint8_t)*text++);
}

int main(void)
{
    static const char beat[] = "ECHO_OK\r\n";
    SysTick_Config(64000u);
    uart7_init();
    uart7_puts(beat);

    uint32_t last_beat = milliseconds;
    uint32_t last_rx = milliseconds;
    for (;;) {
        uint32_t flags = UART7->ISR;
        if (flags & (USART_ISR_ORE | USART_ISR_NE | USART_ISR_FE | USART_ISR_PE)) {
            UART7->ICR = USART_ICR_ORECF | USART_ICR_NECF | USART_ICR_FECF | USART_ICR_PECF;
        }
        if (flags & USART_ISR_RXNE_RXFNE) {
            uint8_t byte = (uint8_t)UART7->RDR;
            uart7_last_rx = byte;
            ++uart7_rx_count;
            last_rx = milliseconds;
            uart7_putc(byte);
        }
        uint32_t now = milliseconds;
        if (now - last_beat >= 500u && now - last_rx >= 50u) {
            last_beat = now;
            uart7_puts(beat);
        }
    }
}
