// QEMU regression scenario only. No physical inputs or actuator writes.
#include "acs.h"
#include <assert.h>
#include <stdio.h>

#ifdef NDEBUG
#error "The emulator scenario requires assertions"
#endif

enum { CPU_HZ = 168000000, TICKS_PER_SECOND = 16, RAW_REFERENCE = 65520 };
enum { ENABLE = 1, TICK_INTERRUPT = 2, CPU_CLOCK = 4 };
#define SYST_CSR (*(volatile uint32_t *)0xE000E010u)
#define SYST_RVR (*(volatile uint32_t *)0xE000E014u)
#define SYST_CVR (*(volatile uint32_t *)0xE000E018u)
_Static_assert(CPU_HZ / TICKS_PER_SECOND <= (1u << 24), "SysTick reload does not fit");

static volatile uint32_t ticks;

void SysTick_Handler(void) {
    ++ticks;
}

static void start_timer(void) {
    SYST_CSR = 0;
    SYST_RVR = CPU_HZ / TICKS_PER_SECOND - 1;
    SYST_CVR = 0;
    SYST_CSR = CPU_CLOCK | TICK_INTERRUPT | ENABLE;
}

// Synthetic rig with 128 counts per metre, increasing on lift.
static const struct AcsKnot table[] = {{-14.5, 0}, {0, 14.5}, {25.5, 40}};
static const struct AcsBox balcony = {{2, -1, 18}, {3, 1, 21}};
static const struct AcsConfig rig = {
    .bounds_confirmed = true, // Applies to the simulated inputs only.
    .encoder = {.modulus = 65536, .max_rate = 256, .max_interval = .25},
    .height = {.counts_per_turn = 128,
               .gear_ratio = 1,
               .count_sign = 1,
               .reference_height = 14.5,
               .table = table,
               .table_count = 3},
    .motion = {.max_age = .125, .acceleration_bound = 4},
    .min_sample_interval = 1.0 / TICKS_PER_SECOND,
    .cycle_delay = 1.0 / TICKS_PER_SECOND,
    .design_up = 1,
    .design_down = 1,
    .up = {.acceleration = 4, .deceleration = 4, .reserve = .125},
    .down = {.acceleration = 4, .deceleration = 4, .reserve = .125},
    .zones = {.h = {2, 15, 19, 25, 36}, .minimum = {1, 1, 1, 1}},
    .geometry = {.drive = {{-.5, -.5, -.5}, {.5, .5, .5}},
                 .links = {{{0, -.4, 0}, 3, .05, 0}, {{0, .4, 0}, 3, .05, 0}},
                 .elevator_half = {.2, .1, .2},
                 .platform = &balcony,
                 .platform_count = 1,
                 .clearance = .25,
                 .max_age = .125},
};

// One stop confirmation and a separate scripted operator action.
static void manual_reset(struct AcsCore *core, const struct AcsPose *p) {
    assert(acs_reset(core, p, p->time, true) == ACS_OK);
    assert(!core->blocked && core->trip.hazards == 0 && core->trip.fault == ACS_OK);
}

int main(void) {
    // At 16 Hz, acceleration of +4 then -4 m/s² gives the following
    // displacements from the reference, in integer encoder counts.
    static const unsigned offsets[] = {0, 0, 1, 4, 9, 16, 23, 28, 31, 32, 32, 32, 32};
    struct AcsCore core;
    const struct AcsSample ref = {.raw = RAW_REFERENCE, .healthy = true, .stop_confirmed = true};
    assert(acs_init(&core, &rig, ref) == ACS_OK && core.blocked);
    puts("ACS / STM32F405 / SysTick 16 Hz / simulated inputs");
    start_timer();
    for (unsigned i = 1; i < sizeof(offsets) / sizeof(*offsets); ++i) {
        while (ticks < i)
            __asm__ volatile("wfi");
        const uint32_t tick = ticks;
        assert(tick == i);
        if (tick == 10) {
            puts("10  Inject missed cycle");
            continue;
        }
        const double now = (double)tick / TICKS_PER_SECOND;
        const struct AcsSample sample = {.raw = (uint16_t)(RAW_REFERENCE + offsets[tick]),
                                         .time = now,
                                         .healthy = true,
                                         .stop_confirmed = tick == 1 || tick >= 9};
        const struct AcsPose pose = {.time = now, .healthy = tick != 6};
        const struct AcsAssessment a = acs_step(&core, &sample, &pose, now);
        switch (tick) {
        case 1:
            assert(a.decision == ACS_NO_THREAT && a.blocked);
            manual_reset(&core, &pose);
            puts("01  Stopped at 14.50 m / manual reset");
            break;
        case 2:
        case 3:
        case 4:
            assert(a.decision == ACS_NO_THREAT && !a.blocked);
            if (tick == 2) puts("02  Lifting / clear");
            break;
        case 5:
            assert(sample.raw == 0 && a.height.metres == 14.625);
            assert(a.decision == ACS_THREAT && a.hazards == ACS_UP_LIMIT && a.blocked);
            assert(a.margins.up == .375 && a.up.distance == .390625);
            puts("05  Counter wrapped / 0.375 m left, 0.390625 m required / BLOCK");
            break;
        case 6:
            assert(a.status == ACS_SENSOR_FAULT && a.blocked);
            assert(a.trip.hazards == ACS_UP_LIMIT && a.trip.fault == ACS_SENSOR_FAULT);
            puts("06  Pose fault / first cause UP_LIMIT retained");
            break;
        case 7:
        case 8:
            assert(a.status == ACS_OK && a.blocked);
            break;
        case 9:
            assert(a.decision == ACS_NO_THREAT && a.blocked && a.height.metres == 14.75);
            assert(a.trip.hazards == ACS_UP_LIMIT && a.trip.fault == ACS_SENSOR_FAULT);
            manual_reset(&core, &pose);
            puts("09  Stopped at 14.75 m / manual reset");
            break;
        case 11:
            assert(a.cycle_overrun && a.status == ACS_CYCLE_OVERRUN && a.blocked);
            assert(acs_reset(&core, &pose, now, true) == ACS_STOP_REQUIRED);
            puts("11  Fresh sample after missed cycle / BLOCK / immediate reset denied");
            break;
        case 12:
            assert(a.status == ACS_OK && a.blocked && a.trip.fault == ACS_CYCLE_OVERRUN);
            manual_reset(&core, &pose);
            puts("12  New stop confirmation / manual reset");
            break;
        }
    }
    SYST_CSR = 0;
    puts("ACS demo OK");
    return 0;
}
