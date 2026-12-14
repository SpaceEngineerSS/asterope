/*
 * What a C program needs before `main` on a bare Cortex-M7, and a console
 * through the debugger's semihosting channel, which QEMU answers.
 */
#include <stdint.h>

extern uint32_t __stack_top, __data_start, __data_end, __data_load, __bss_start, __bss_end;
int main(void);

static uint32_t semihost(uint32_t operation, const void *argument) {
    register uint32_t r0 __asm__("r0") = operation;
    register const void *r1 __asm__("r1") = argument;
    __asm__ volatile("bkpt 0xab" : "+r"(r0) : "r"(r1) : "memory");
    return r0;
}

void console(const char *text) {
    semihost(0x04, text); /* SYS_WRITE0 */
}

void console_number(uint32_t value) {
    char digits[11];
    char *place = digits + sizeof digits - 1;
    *place = 0;
    do {
        *--place = (char)('0' + value % 10);
        value /= 10;
    } while (value);
    console(place);
}

static void leave(uint32_t code) {
    /* SYS_EXIT with the reason in the register, which is all a 32-bit
     * target can pass: ADP_Stopped_ApplicationExit ends the emulator with
     * status 0, ADP_Stopped_RunTimeErrorUnknown with status 1. */
    semihost(0x18, (const void *)(uintptr_t)(code == 0 ? 0x20026u : 0x20023u));
    for (;;) {
    }
}

void Reset(void) {
    /* Full access to the floating-point unit, which the library uses. */
    *(volatile uint32_t *)0xE000ED88 |= 0xFu << 20;
    __asm__ volatile("dsb\nisb");
    const uint32_t *source = &__data_load;
    for (uint32_t *target = &__data_start; target < &__data_end;) {
        *target++ = *source++;
    }
    for (uint32_t *word = &__bss_start; word < &__bss_end;) {
        *word++ = 0;
    }
    leave((uint32_t)main());
}

static void fault(void) {
    console("fault\n");
    leave(1);
}

/* Initial stack pointer, reset and the exceptions, at address zero. */
__attribute__((section(".vectors"), used)) static void (*const vectors[16])(void) = {
    (void (*)(void))(uintptr_t)&__stack_top,
    Reset,
    fault,
    fault,
    fault,
    fault,
    fault,
    0,
    0,
    0,
    0,
    fault,
    fault,
    0,
    fault,
    fault,
};
