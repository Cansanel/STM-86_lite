// ============================================================================
// USART1 (CH340X) driver with interrupt-driven RX/TX rings
// ============================================================================
#include "board.h"
#include "bsp_uart.h"

#define UART_RX_SIZE 4096
#define UART_TX_SIZE 1024

static volatile uint8_t rx_buf[UART_RX_SIZE];
static volatile uint16_t rx_head, rx_tail;
static volatile uint32_t rx_overflow;

// TX ring: uart_write_byte() queues instead of spinning on TXE, so console and
// protocol output overlap with emulation. The ring is pumped from the main
// loop (polling TXE keeps simulator compatibility) and on demand when full.
static volatile uint8_t tx_buf[UART_TX_SIZE];
static volatile uint16_t tx_head, tx_tail;
static volatile uint16_t tx_overflow;   // bytes dropped because the ring was full

static uint32_t ring_next(uint32_t i, uint32_t size) { return (i + 1) % size; }

void uart_init(uint32_t baud)
{
    RCC_APB2ENR |= RCC_APB2ENR_USART1EN;
    (void)RCC_APB2ENR;

    // PA9 TX, PA10 RX, AF7
    gpio_config(PIN_USART1_TX, GPIO_MODE_AF, GPIO_PULL_NONE, 0, 3, 7);
    gpio_config(PIN_USART1_RX, GPIO_MODE_AF, GPIO_PULL_UP, 0, 3, 7);

    USART1->CR1 = 0;
    USART1->CR2 = 0;
    USART1->CR3 = 0;
    uint32_t pclk = board_apb2_hz();
    USART1->BRR = (pclk + baud / 2u) / baud;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

    rx_head = rx_tail = 0;
    tx_head = tx_tail = 0;
    tx_overflow = 0;
    rx_overflow = 0;

    NVIC_IPR(37) = 5 << 4;       // USART1, lower priority than audio
    NVIC_ISER(1) |= (1u << (37 - 32));
}

void uart_deinit(void)
{
    USART1->CR1 = 0;
    NVIC_ICER(1) |= (1u << (37 - 32));
}

// Drain as much of the TX ring as the transmitter accepts right now.
void uart_tx_pump(void)
{
    while (tx_head != tx_tail && (USART1->SR & USART_SR_TXE)) {
        USART1->DR = tx_buf[tx_head];
        tx_head = (uint16_t)((tx_head + 1) & (UART_TX_SIZE - 1));
    }
}

void uart_write_byte(uint8_t b)
{
    // Never block the emulator on the host link: at 115200 a full ring drains
    // at ~11.5 kB/s, so waiting on it would stall the CPU for tens of ms. When
    // the ring is full the byte is dropped; the host sees a truncated frame and
    // rejects it on CRC, which is far cheaper than a stalled guest.
    uint16_t next = (uint16_t)((tx_tail + 1) & (UART_TX_SIZE - 1));
    if (next == tx_head) {
        tx_overflow++;
        return;
    }

    tx_buf[tx_tail] = b;
    tx_tail = next;
    uart_tx_pump();
}

void uart_write(const void *data, uint32_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    while (len--)
        uart_write_byte(*p++);
}

void uart_write_str(const char *s)
{
    while (*s)
        uart_write_byte((uint8_t)*s++);
}

int uart_rx_available(void)
{
    return rx_head != rx_tail;
}

int uart_read_byte(void)
{
    if (rx_head == rx_tail)
        return -1;
    uint8_t b = rx_buf[rx_tail];
    rx_tail = ring_next(rx_tail, UART_RX_SIZE);
    return b;
}

int uart_peek_byte(void)
{
    if (rx_head == rx_tail)
        return -1;
    return rx_buf[rx_tail];
}

void uart_flush(void)
{
    uint32_t guard = 10000000;
    while (tx_head != tx_tail && guard--)
        uart_tx_pump();
    guard = 1000000;
    while (!(USART1->SR & USART_SR_TC) && guard--)
        ;
}

uint32_t uart_rx_overflow_count(void)
{
    return rx_overflow;
}

// Polling fallback: some simulators (and a few silicon errata paths) set
// RXNE without delivering the NVIC interrupt. Draining here is harmless on
// real hardware because the ISR normally consumes the byte first.
void uart_poll_rx(void)
{
    if (!(USART1->SR & (USART_SR_RXNE | USART_SR_ORE)))
        return;

    uint32_t prim;
    __asm volatile("mrs %0, primask" : "=r"(prim));
    __asm volatile("cpsid i");
    while (USART1->SR & (USART_SR_RXNE | USART_SR_ORE)) {
        uint8_t b = (uint8_t)USART1->DR;
        uint32_t next = ring_next(rx_head, UART_RX_SIZE);
        if (next == rx_tail) {
            rx_overflow++;
        } else {
            rx_buf[rx_head] = b;
            rx_head = next;
        }
    }
    if (!prim)
        __asm volatile("cpsie i");
}

void USART1_IRQHandler(void)
{
    uint32_t sr = USART1->SR;

    if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
        uint32_t prim;
        __asm volatile("mrs %0, primask" : "=r"(prim));
        __asm volatile("cpsid i");
        uint8_t b = (uint8_t)USART1->DR;
        uint32_t next = ring_next(rx_head, UART_RX_SIZE);
        if (next == rx_tail) {
            rx_overflow++;
        } else {
            rx_buf[rx_head] = b;
            rx_head = next;
        }
        if (!prim)
            __asm volatile("cpsie i");
    }

    if (sr & (USART_SR_TC | USART_SR_IDLE)) {
        // Reading SR followed by DR clears these flags.
        (void)USART1->DR;
    }
}
