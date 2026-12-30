// QEMU STM32F405 only. The host clock gates each 1/32 s virtual interval.
// No pin remapping, clock tree or electrical interfaces are configured here.
#include "serial.h"

#define REG(addr) (*(volatile uint32_t *)(addr))
#define USART_SR REG(0x40011000u)
#define USART_DR REG(0x40011004u)
#define USART_CR1 REG(0x4001100cu)
#define SYST_CSR REG(0xe000e010u)
#define SYST_RVR REG(0xe000e014u)
#define SYST_CVR REG(0xe000e018u)
#define NVIC_ISER1 REG(0xe000e104u)
enum { RXNE = 1u << 5, TXE = 1u << 7, UE = 1u << 13, RE = 4, TE = 8, RXNEIE = 32 };

static volatile uint8_t fifo[1024];
static volatile uint16_t head, tail;
static volatile unsigned tick_done;

void USART1_Handler(void) {
    if (USART_SR & RXNE) {
        uint8_t byte = USART_DR;
        // Only one frame may be outstanding. A lost byte causes a frame
        // error or a host timeout; neither permits an automatic restart.
        const uint16_t next = (head + 1) % sizeof fifo;
        if (next != tail) {
            fifo[head] = byte;
            head = next;
        }
    }
}

void SysTick_Handler(void) {
    SYST_CSR = 0;
    tick_done = 1;
}

// Do not sleep between a condition becoming true and checking it.
static void wait_for_interrupt(void) {
    __asm__ volatile("wfi" ::: "memory");
}

void wait_tick(void) {
    tick_done = 0;
    SYST_RVR = 168000000 / 32 - 1;
    SYST_CVR = 0;
    SYST_CSR = 7; // CPU clock, interrupt, enable
    while (!tick_done) {
        __asm__ volatile("cpsid i" ::: "memory");
        if (!tick_done) wait_for_interrupt();
        __asm__ volatile("cpsie i" ::: "memory");
    }
}

void serial_init(void) {
    USART_CR1 = UE | RE | TE | RXNEIE;
    NVIC_ISER1 = 1u << (37 - 32);
}

void serial_send(const void *src, size_t length) {
    const uint8_t *p = src;
    while (length--) {
        while (!(USART_SR & TXE)) {
        }
        USART_DR = *p++;
    }
}

void serial_read(void *dst, size_t length) {
    uint8_t *p = dst;
    while (length--) {
        while (tail == head) {
            __asm__ volatile("cpsid i" ::: "memory");
            if (tail == head) wait_for_interrupt();
            __asm__ volatile("cpsie i" ::: "memory");
        }
        *p++ = fifo[tail];
        tail = (tail + 1) % sizeof fifo;
    }
}
