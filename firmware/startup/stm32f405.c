// QEMU-only startup. Core exceptions and USART1 only.
#include <stdint.h>

extern uint32_t _stack_top, _data_load, _data_start, _data_end, _bss_start, _bss_end;
extern int main(void);
extern _Noreturn void board_exit(int code);
extern void SysTick_Handler(void);

static _Noreturn void fault(void) {
    board_exit(2);
}

_Noreturn void Reset_Handler(void) {
    const uint32_t *from = &_data_load;
    for (uint32_t *p = &_data_start; p < &_data_end; ++p)
        *p = *from++;
    for (uint32_t *p = &_bss_start; p < &_bss_end; ++p)
        *p = 0;
    board_exit(main());
}

// The test image has no periodic interrupts.
void SysTick_Handler(void) __attribute__((weak, alias("fault")));
void USART1_Handler(void) __attribute__((weak, alias("fault")));

__attribute__((section(".vectors"), used)) const uintptr_t vectors[16 + 38] = {
    [0] = (uintptr_t)&_stack_top,
    [1] = (uintptr_t)Reset_Handler,
    [2] = (uintptr_t)fault,
    [3] = (uintptr_t)fault,
    [4] = (uintptr_t)fault,
    [5] = (uintptr_t)fault,
    [6] = (uintptr_t)fault,
    [11] = (uintptr_t)fault,
    [12] = (uintptr_t)fault,
    [14] = (uintptr_t)fault,
    [15] = (uintptr_t)SysTick_Handler,
    [16 + 37] = (uintptr_t)USART1_Handler,
};
