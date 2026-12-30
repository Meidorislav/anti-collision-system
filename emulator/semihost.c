// Minimal Arm semihosting for trusted QEMU test images only.
#include <stdint.h>
#include <stdio.h>
#include <assert.h>

enum { SYS_WRITE0 = 0x04, SYS_EXIT_EXTENDED = 0x20, APPLICATION_EXIT = 0x20026 };

static void request(int operation, const void *args) {
    register int r0 __asm__("r0") = operation;
    register const void *r1 __asm__("r1") = args;
    __asm__ volatile("bkpt 0xab" : "+r"(r0), "+r"(r1)::"memory");
}

int puts(const char *text) {
    request(SYS_WRITE0, text);
    request(SYS_WRITE0, "\n");
    return 0;
}

_Noreturn void board_exit(int code) {
    if (code == 2) puts("Unhandled Cortex-M exception");
    const uint32_t args[] = {APPLICATION_EXIT, (uint32_t)code};
    request(SYS_EXIT_EXTENDED, args);
    for (;;) {
    }
}

_Noreturn void __assert_func(const char *file, int line, const char *function, const char *expr) {
    (void)line;
    puts("Assertion failed");
    puts(file);
    if (function) puts(function);
    puts(expr);
    board_exit(1);
}
