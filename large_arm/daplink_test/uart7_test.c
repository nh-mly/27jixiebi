/* Standalone STM32H723VG UART7 smoke test. No RTOS, CAN or arm initialization. */
#include "stm32h723xx.h"
#include "arm_link.h"

static volatile uint32_t milliseconds;
volatile uint32_t uart7_errors;

/* The project startup calls newlib's __libc_init_array without CRT startup files. */
void _init(void) {}

void SysTick_Handler(void) { ++milliseconds; }

static uint32_t boot_id(void)
{
    /* Fresh test session for every reset. HSI48 is the default RNG clock. */
    RCC->CR |= RCC_CR_HSI48ON;
    uint32_t start = milliseconds;
    while (!(RCC->CR & RCC_CR_HSI48RDY)) {
        if (milliseconds - start >= 50u) NVIC_SystemReset();
    }
    RCC->D2CCIP2R &= ~RCC_D2CCIP2R_RNGSEL;
    RCC->AHB2ENR |= RCC_AHB2ENR_RNGEN;
    (void)RCC->AHB2ENR;
    RNG->CR |= RNG_CR_RNGEN;
    start = milliseconds;
    while (milliseconds - start < 50u) {
        if (RNG->SR & RNG_SR_DRDY) {
            uint32_t id = RNG->DR;
            if (id) return id;
        }
    }
    /* Only for this isolated bench build; do not reuse a constant ID. */
    NVIC_SystemReset();
}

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

int main(void)
{
    static arm_link_t link;
    static const float pattern[ARM_LINK_AXES] = {0.125f, -0.25f, 0.375f, -0.5f, 0.625f, -0.75f};
    uint8_t tx[ARM_LINK_FRAME_SIZE];
    unsigned index = sizeof tx;
    SysTick_Config(64000u);
    uart7_init();
    if (!arm_link_init(&link, boot_id(), 0x3fu)) {
        for (;;) {}
    }
    uint32_t previous = milliseconds;
    for (;;) {
        uint32_t flags = UART7->ISR;
        if (flags & (USART_ISR_ORE | USART_ISR_NE | USART_ISR_FE | USART_ISR_PE)) {
            UART7->ICR = USART_ICR_ORECF | USART_ICR_NECF | USART_ICR_FECF | USART_ICR_PECF;
            ++uart7_errors;
        }
        if (flags & USART_ISR_RXNE_RXFNE) {
            uint8_t byte = (uint8_t)UART7->RDR;
            arm_link_feed(&link, &byte, 1u, milliseconds);
        }
        uint32_t now = milliseconds;
        if (index == sizeof tx && now - previous >= 50u) {
            previous = now;
            arm_link_feedback(&link, now, pattern, 0x3fu, 0, tx);
            index = 0;
        }
        if (index < sizeof tx && (flags & USART_ISR_TXE_TXFNF)) {
            UART7->TDR = tx[index++];
        }
    }
}
