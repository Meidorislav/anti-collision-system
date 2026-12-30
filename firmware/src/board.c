// Interactive QEMU target. All decisions about clearance and limits run on ARM.
// Wire format and the synthetic plant live in emulator/bench.py.
#include "acs.h"
#include "serial.h"

enum { HZ = 32, K = 1024, FRAME = 0x31534341, MAX_EDGES = 512 };
enum {
    BOOT = 1,
    RESET = 2,
    BIND = 4,
    SKIP = 8,
    NO_SAMPLE = 16,
    ENCODER_BAD = 32,
    POSE_BAD = 64,
    STOPPED = 128,
    OUTPUT_ACTIVE = 256,
    TEST_FAILED = 512,
    POSE_OLD = 1024
};
enum { OUTPUT_TIMEOUT = 1, STOP_TIMEOUT = 2 };
enum { SEQ, FLAGS, WINDING, EXTENSION, LEFT, RIGHT, ZONE0, EDGES = ZONE0 + 5, WORDS };
static const double ends[] = {32, 64, 96, 128, 160};
static const struct AcsBox balcony[] = {{{1.55, -1.7, 18.5}, {4, 1.7, 21.5}},
                                        {{1.55, -1.7, 21.5}, {1.67, 1.7, 22.8}}};
static const struct AcsConfig plant = {
    .bounds_confirmed = true, // synthetic plant only
    .encoder = {.modulus = 65536, .max_rate = 12000, .max_interval = .25},
    .height = {.counts_per_turn = K,
               .gear_ratio = 1,
               .count_sign = 1,
               .lines = 10,
               .first_diameter = .80,
               .rope_diameter = .02,
               .layer_ends = ends,
               .layer_count = 5},
    .height_error = .0005,
    .motion = {.max_age = 2.0 / HZ, .acceleration_bound = 3.0},
    .min_sample_interval = 1.0 / HZ,
    .cycle_delay = 1.0 / HZ,
    .output_delay = 1.0 / HZ,
    .up = {.brake_delay = 3.0 / HZ, .acceleration = 1.6, .deceleration = 2.5, .reserve = .10},
    .down = {.brake_delay = 3.0 / HZ, .acceleration = 1.6, .deceleration = 2, .reserve = .10},
    .design_up = 2,
    .design_down = 2,
    .zones = {.minimum = {1, 1, 1, 1}, .error = {.01, .01, .01, .01, .01}},
    .geometry = {.drive = {{-.5, -.5, -.5}, {.5, .5, .5}},
                 .links = {{{0, -.4, 0}, 3, .06, .55}, {{0, .4, 0}, 3, .06, .55}},
                 .elevator_half = {.23, .12, .20},
                 .platform = balcony,
                 .platform_count = 2,
                 .clearance = .30,
                 .extension_speed = .40,
                 .lateral_sway = .05,
                 .max_age = 2.0 / HZ,
                 .extra_time = .0625,
                 .rollback = .02,
                 .max_vertical_acceleration = 3.0}};

static struct AcsCore core;
static struct AcsConfig config;
static uint32_t ticks, mismatch_ticks, moving_ticks, interlock;
static uint16_t counter;
static unsigned phase;
static bool output = true;
static double pose_time;

// Bits 0..3 carry A, B, inverted A, inverted B. Check both differential
// pairs and count every Gray transition, including reverse and wrap.
static bool decode(uint8_t lines) {
    static const int8_t delta[4][4] = {{0, 1, -1, 0}, {-1, 0, 0, 1}, {1, 0, 0, -1}, {0, -1, 1, 0}};
    unsigned ab = lines & 3;
    int d = delta[phase][ab];
    if ((lines >> 2) != (ab ^ 3) || d == 0) return false;
    phase = ab;
    counter = (uint16_t)(counter + d);
    return true;
}

static uint32_t sum(const uint8_t *buf, size_t n) {
    uint32_t total = 0;
    while (n--)
        total += *buf++;
    return total;
}

static int32_t mm(double metres) {
    return (int32_t)(metres * 1000 + (metres < 0 ? -.5 : .5));
}

static void process(const int32_t *in, const uint8_t *edges) {
    const unsigned f = in[FLAGS];
    if (f & BOOT) {
        ticks = interlock = moving_ticks = mismatch_ticks = 0;
        output = true;
        config = plant;
        for (unsigned i = 0; i < 5; i++)
            config.zones.h[i] = in[ZONE0 + i] / 1000.0;
    }
    const unsigned elapsed = (f & SKIP) ? 2 : 1;
    for (unsigned i = 0; i < elapsed; i++)
        wait_tick();
    ticks += elapsed;
    double now = ticks / (double)HZ;
    bool healthy = !(f & ENCODER_BAD);
    for (int i = 0; i < in[EDGES]; i++)
        if (!decode(edges[i])) healthy = false;
    const bool stopped = (f & STOPPED) != 0, feedback = (f & OUTPUT_ACTIVE) != 0;
    if (!(f & POSE_OLD)) pose_time = now;
    const double x = in[EXTENSION] * .001;
    // Bench._move freezes both link angles and extension on inhibit,
    // independently of the hoist brake. This is a QEMU-only contract.
    struct AcsPose pose = {.time = pose_time,
                           .healthy = !(f & POSE_BAD),
                           .extension = {x - .001, x + .001},
                           .held_on_block = true};
    for (unsigned i = 0; i < 2; i++) {
        const double theta = in[LEFT + i] * .000001;
        pose.angle[i] = (struct AcsRange){theta - .0001, theta + .0001};
    }
    struct AcsSample sample = {counter, now, healthy, stopped};
    enum AcsStatus action = ACS_OK;
    if (f & (BOOT | BIND)) {
        if (!stopped || !healthy || (f & NO_SAMPLE) || (!(f & BOOT) && (!output || !feedback))) {
            action = ACS_RESET_DENIED;
        } else {
            const unsigned winding = (unsigned)in[WINDING];
            static const unsigned gray[] = {0, 1, 3, 2};
            phase = gray[winding % 4];
            sample.raw = counter = (uint16_t)winding;
            // Bind at the independently supplied position of the virtual drum.
            // Keep the winding origin for the height model.
            struct AcsHeight anchor = acs_measure_height(&plant.height, winding, now, 0);
            config.height.reference_count = winding;
            config.height.reference_turns = winding / (double)K;
            config.height.reference_height = anchor.metres;
            action =
                (f & BOOT) ? acs_init(&core, &config, sample) : acs_rebind(&core, &config, sample);
        }
    }
    const bool binding = (f & (BOOT | BIND)) && action == ACS_OK;
    struct AcsAssessment a =
        acs_step(&core, binding || ((f & NO_SAMPLE) && healthy) ? NULL : &sample, &pose, now);
    // Compare feedback with the command outstanding during the preceding interval.
    mismatch_ticks = feedback != output ? mismatch_ticks + elapsed : 0;
    moving_ticks = output && !stopped ? moving_ticks + elapsed : 0;
    if (mismatch_ticks > 2) interlock |= OUTPUT_TIMEOUT;
    if (moving_ticks > 40) interlock |= STOP_TIMEOUT;
    if (f & RESET) {
        if (!output || !feedback || !stopped || !healthy || (f & NO_SAMPLE) || binding ||
            a.status != ACS_OK)
            action = ACS_RESET_DENIED;
        else {
            action = acs_reset(&core, &pose, now, !(f & TEST_FAILED));
            if (action == ACS_OK) interlock = 0;
        }
    }
    output = core.blocked || interlock || a.decision != ACS_NO_THREAT;
    if (!output) moving_ticks = 0;
    int32_t out[] = {FRAME,
                     in[SEQ],
                     (int32_t)ticks,
                     a.status,
                     a.decision,
                     (int32_t)a.hazards,
                     output,
                     core.encoder.bound,
                     core.trip.hazards,
                     core.trip.fault,
                     action,
                     interlock,
                     counter,
                     phase,
                     a.margins.area,
                     a.motion.direction,
                     mm(a.height.metres),
                     mm(a.motion.speed),
                     mm(a.down.distance),
                     mm(a.up.distance),
                     mm(a.margins.down),
                     mm(a.margins.up),
                     mm(a.gap.metres),
                     a.gap.part,
                     mm(a.motion.error),
                     mm(a.motion.age),
                     (int32_t)(core.trip.hazard_time * HZ),
                     (int32_t)(core.trip.fault_time * HZ),
                     (int32_t)core.encoder.counts};
    serial_send(out, sizeof(out));
    uint32_t check = sum((const uint8_t *)out, sizeof(out));
    serial_send(&check, sizeof(check));
}

// A malformed frame or unexpected exception requires a fresh session.
// No semihosting in the interactive image. The host detects loss of replies.
_Noreturn void board_exit(int code) {
    (void)code;
    __asm__ volatile("cpsid i" ::: "memory");
    for (;;)
        __asm__ volatile("wfi");
}

int main(void) {
    serial_init();
    serial_send("ACS1", 4);
    uint32_t expected = 1;
    for (;;) {
        int32_t frame[WORDS + 1];
        uint8_t edges[MAX_EDGES];
        uint32_t check;
        serial_read(frame, sizeof(frame));
        int32_t *in = frame + 1;
        if (frame[0] != FRAME || (uint32_t)in[SEQ] != expected++ || (unsigned)in[EDGES] > MAX_EDGES)
            return 1;
        serial_read(edges, in[EDGES]);
        serial_read(&check, sizeof(check));
        if (check != sum((const uint8_t *)frame, sizeof(frame)) + sum(edges, in[EDGES])) return 1;
        process(in, edges);
    }
}
