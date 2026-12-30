#include "acs.h"
#include <assert.h>
#include <float.h>
#include <math.h>

// Synthetic dimensions and timings for deterministic tests only.
static const struct AcsKnot table[] = {{-12, 0}, {0, 12}, {28, 40}};
static const struct AcsBox far_platform = {{20, -1, 9}, {21, 1, 13}};
static const struct AcsConfig rig = {
    .bounds_confirmed = true,
    .encoder = {.modulus = 65536, .max_rate = 20000, .max_interval = 1.5},
    .height = {.counts_per_turn = 1000,
               .gear_ratio = 1,
               .count_sign = 1,
               .reference_count = 10000,
               .reference_height = 12,
               .table = table,
               .table_count = 3},
    .motion = {.max_age = .75},
    .down = {.deceleration = 1},
    .up = {.deceleration = 2},
    .cycle_delay = .25,
    .output_delay = .25,
    .design_down = 1,
    .design_up = 1,
    .zones = {.h = {2, 15, 19, 25, 36}, .minimum = {1, 1, 1, 1}},
    .geometry = {.drive = {{-.5, -.5, -.5}, {.5, .5, .5}},
                 .links = {{{0, -.4, 0}, 3, .05, 0}, {{0, .4, 0}, 3, .05, 0}},
                 .elevator_half = {.2, .1, .2},
                 .platform = &far_platform,
                 .platform_count = 1,
                 .clearance = .25,
                 .max_age = .5}};
static const struct AcsSample ref = {65000, 0, true, true};

static struct AcsSample sample(int delta, double t, bool stopped) {
    return (struct AcsSample){(65000 + delta + 65536) % 65536, t, true, stopped};
}

static struct AcsPose pose(double t) {
    return (struct AcsPose){.time = t, .healthy = true};
}

static struct AcsAssessment direct_step(struct AcsCore *s, int delta, double t, bool stopped) {
    struct AcsSample reading = sample(delta, t, stopped);
    struct AcsPose p = pose(t);
    return acs_step(s, &reading, &p, t);
}

// The synthetic rig delivers one encoder reading per second. The protection
// task runs four times as often, including before the first full pair.
static struct AcsAssessment step(struct AcsCore *s, int delta, double t, bool stopped) {
    if (s->config && t - s->last_check <= 1) {
        while (t - s->last_check > .25) {
            const double now = s->last_check + .25;
            const struct AcsPose p = pose(now);
            acs_step(s, NULL, &p, now);
        }
    }
    return direct_step(s, delta, t, stopped);
}

static void test_deadline(void) {
    struct AcsCore s;
    assert(acs_init(&s, &rig, ref) == ACS_OK);
    struct AcsAssessment a = direct_step(&s, 0, .25, true);
    assert(a.status == ACS_OK && !a.cycle_overrun);
    struct AcsPose p = pose(.25);
    assert(acs_reset(&s, &p, .25, true) == ACS_OK);

    // Reproduce a missed task invocation with perfectly fresh sensor data.
    a = direct_step(&s, 0, 1.25, true);
    assert(a.cycle_overrun && a.status == ACS_CYCLE_OVERRUN);
    assert(a.decision == ACS_UNAVAILABLE && a.blocked);
    assert(a.trip.fault == ACS_CYCLE_OVERRUN && a.trip.fault_time == 1.25);
    p = pose(1.25);
    assert(acs_reset(&s, &p, 1.25, true) == ACS_STOP_REQUIRED);
    a = direct_step(&s, 0, 1.5, true);
    assert(a.status == ACS_OK && a.blocked && a.trip.fault == ACS_CYCLE_OVERRUN);
    p = pose(1.5);
    assert(acs_reset(&s, &p, 1.5, true) == ACS_OK);
    assert(!s.blocked && s.trip.fault == ACS_OK);
    p = pose(1.875);
    assert(acs_reset(&s, &p, 1.875, true) == ACS_CYCLE_OVERRUN && s.blocked);

    assert(acs_init(&s, &rig, ref) == ACS_OK);
    p = pose(.375);
    a = acs_step(&s, NULL, &p, .375);
    assert(a.cycle_overrun && a.status == ACS_CYCLE_OVERRUN && a.blocked);
    a = acs_step(&s, NULL, &p, 2);
    assert(a.status == ACS_STALE && a.cycle_overrun && !s.encoder.bound);
    assert(direct_step(&s, 0, 2.25, true).status == ACS_LOST_REFERENCE);
}

static void test_trip_history(void) {
    struct AcsCore s;
    assert(acs_init(&s, &rig, ref) == ACS_OK);
    assert(step(&s, 0, 1, true).trip.fault == ACS_OK);
    struct AcsPose p = pose(1);
    assert(acs_reset(&s, &p, 1, true) == ACS_OK);
    struct AcsAssessment a = step(&s, 2000, 2, false);
    assert(a.hazards == ACS_UP_LIMIT && a.trip.hazards == ACS_UP_LIMIT);
    assert(a.trip.hazard_time == 2 && a.trip.fault == ACS_OK);
    p = pose(2.125);
    p.healthy = false;
    a = acs_step(&s, NULL, &p, 2.125);
    assert(a.status == ACS_SENSOR_FAULT && a.hazards == 0 && a.blocked);
    assert(a.trip.hazards == ACS_UP_LIMIT && a.trip.fault == ACS_SENSOR_FAULT);
    assert(a.trip.hazard_time == 2 && a.trip.fault_time == 2.125);
    a = direct_step(&s, -1000, 2.375, false);
    assert(a.hazards == ACS_DOWN_LIMIT && a.trip.hazards == ACS_UP_LIMIT);
    a = direct_step(&s, -1000, 2.625, true);
    assert(a.decision == ACS_NO_THREAT && a.blocked && a.trip.hazard_time == 2);
    p = pose(2.625);
    assert(acs_reset(&s, &p, 2.625, false) == ACS_SELF_TEST_FAILED);
    assert(s.trip.fault == ACS_SENSOR_FAULT && s.trip.fault_time == 2.125);
    assert(direct_step(&s, -1000, 2.875, true).trip.hazards == ACS_UP_LIMIT);
    p = pose(2.875);
    assert(acs_reset(&s, &p, 2.875, true) == ACS_OK);
    a = acs_step(&s, NULL, &p, 2.875);
    assert(!a.blocked && !a.trip.hazards && a.trip.fault == ACS_OK);
    assert(a.trip.hazard_time == 0 && a.trip.fault_time == 0);

    // An encoder failure requires a new calibration, not a cold start.
    assert(acs_rebind(NULL, &rig, ref) == ACS_BAD_CONFIG);
    struct AcsCore empty = {0};
    assert(acs_rebind(&empty, &rig, ref) == ACS_BAD_CONFIG);
    assert(acs_init(&s, &rig, ref) == ACS_OK);
    assert(direct_step(&s, 1000, .25, false).hazards == ACS_UP_LIMIT);
    struct AcsSample bad = sample(1000, .5, false);
    bad.healthy = false;
    assert(acs_step(&s, &bad, &p, .5).status == ACS_SENSOR_FAULT);
    assert(acs_rebind(&s, &rig, bad) == ACS_SENSOR_FAULT);
    assert(acs_rebind(&s, &rig, ref) == ACS_BAD_TIME);
    assert(s.blocked && !s.encoder.bound);
    assert(acs_rebind(&s, &rig, sample(0, .75, true)) == ACS_OK);
    assert(s.blocked && !s.have_pair);
    a = direct_step(&s, 0, 1, true);
    assert(a.trip.hazards == ACS_UP_LIMIT && a.trip.fault == ACS_SENSOR_FAULT);
    assert(a.trip.hazard_time == .25 && a.trip.fault_time == .5);
    p = pose(1);
    assert(acs_reset(&s, &p, 1, true) == ACS_OK && !s.trip.hazards);
}

static void test_design_uncertainty(void) {
    struct AcsCore s;
    struct AcsConfig c = rig;
    c.motion.extra_speed_error = 10;
    assert(acs_init(&s, &c, ref) == ACS_NO_WORKSPACE && s.blocked);
    c = rig;
    c.height_error = .02;
    assert(acs_init(&s, &c, ref) == ACS_BAD_CONFIG);
    c.min_sample_interval = .01;
    assert(acs_init(&s, &c, ref) == ACS_NO_WORKSPACE);
    c.min_sample_interval = .125;
    assert(acs_init(&s, &c, ref) == ACS_OK);
    assert(direct_step(&s, 0, .125, true).status == ACS_OK);
    assert(direct_step(&s, 0, .1875, true).status == ACS_BAD_TIME);
    c = rig;
    c.motion.time_error = c.encoder.time_error = .0625;
    c.min_sample_interval = .125;
    assert(acs_init(&s, &c, ref) == ACS_BAD_CONFIG);
    c.min_sample_interval = .15;
    assert(acs_init(&s, &c, ref) == ACS_NO_WORKSPACE);
    c.min_sample_interval = .25;
    assert(acs_init(&s, &c, ref) == ACS_OK);
    c.motion.acceleration_bound = 5;
    assert(acs_init(&s, &c, ref) == ACS_NO_WORKSPACE);
}

static void test_geometry(void) {
    struct AcsBox boxes[] = {far_platform, {{.75, -.1, 12}, {1, .1, 12.1}}};
    struct AcsGeometry g = rig.geometry;
    g.platform = boxes;
    g.platform_count = 2;
    struct AcsPose p = pose(0);
    const struct AcsRange h = {12, 12};
    struct AcsGap gap;
    assert(acs_clearance(&g, &p, h, 0, &gap) == ACS_OK && gap.part == ACS_DRIVE);
    assert(gap.obstacle == 1 && gap.metres <= .25 && gap.metres > .249999);
    g.extension_speed = .25;
    assert(acs_clearance(&g, &p, h, 1, &gap) == ACS_OK && gap.metres == 0);
    g.extension_speed = 0;
    boxes[1] = (struct AcsBox){{-.01, -.41, 10}, {.01, -.39, 10.1}};
    assert(acs_clearance(&g, &p, h, 0, &gap) == ACS_OK && gap.part == ACS_LINK_1 &&
           gap.metres == 0);
    boxes[1].lo.y = .39;
    boxes[1].hi.y = .41;
    assert(acs_clearance(&g, &p, h, 0, &gap) == ACS_OK && gap.part == ACS_LINK_2 &&
           gap.metres == 0);
    boxes[1].lo.y = 1.45;
    boxes[1].hi.y = 2;
    assert(acs_clearance(&g, &p, h, 0, &gap) == ACS_OK && fabs(gap.metres - 1) < 1e-12);
    g.lateral_sway = 1;
    assert(acs_clearance(&g, &p, h, 0, &gap) == ACS_OK && gap.metres == 0);
    g.lateral_sway = 0;
    boxes[1] = (struct AcsBox){{-.01, -.1, 8.75}, {.01, .1, 8.8}};
    // Both endpoints clear. Only the intervening arc reaches the obstacle.
    for (int sign = -1; sign <= 1; sign += 2) {
        p.angle[0] = p.angle[1] = (struct AcsRange){sign * .9, sign * .9};
        assert(acs_clearance(&g, &p, h, 0, &gap) == ACS_OK && gap.metres > .25);
    }
    p.angle[0] = p.angle[1] = (struct AcsRange){-.9, .9};
    assert(acs_clearance(&g, &p, h, 0, &gap) == ACS_OK && gap.metres == 0 &&
           gap.part == ACS_ELEVATOR);
    p.angle[0] = (struct AcsRange){-2, 2};
    assert(acs_clearance(&g, &p, h, 0, &gap) == ACS_OK && gap.metres == 0);
    g.links[0].max_angular_speed = 2;
    assert(acs_clearance(&g, &p, h, 1, &gap) == ACS_OK && gap.metres == 0);
    p.angle[1].hi = 4;
    assert(acs_clearance(&g, &p, h, 0, &gap) == ACS_SENSOR_FAULT);
    p = pose(0);
    p.extension.lo = 1;
    assert(acs_clearance(&g, &p, h, 0, &gap) == ACS_SENSOR_FAULT);
    p = pose(0);
    assert(acs_clearance(&g, &p, h, DBL_MAX, &gap) == ACS_OVERFLOW);
    g.platform_count = 0;
    assert(acs_clearance(&g, &p, h, 0, &gap) == ACS_BAD_GEOMETRY);
}

// Put a small obstacle on a known link centreline during the sweep.
// The model must never report positive clearance for these positions.
static void test_link_sweep(void) {
    struct AcsGeometry g = rig.geometry;
    struct AcsBox target;
    g.platform = &target;
    g.extension_speed = .2;
    struct AcsPose p = pose(0);
    for (int i = 0; i < 2; ++i) {
        g.links[i].max_angular_speed = .5;
        const double y = g.links[i].pivot.y;
        for (int k = -12; k <= 12; ++k) {
            const double initial = k * .2;
            p.angle[i] = (struct AcsRange){initial, initial};
            for (int j = -5; j <= 5; ++j) {
                const double t = fabs((double)j) / 5.0;
                const double angle = initial + j * .1;
                for (int r = 1; r <= 6; ++r) {
                    const double x = .2 * t + .5 * r * sin(angle);
                    const double z = 12 + t - .5 * r * cos(angle);
                    target = (struct AcsBox){{x - .001, y - .001, z - .001},
                                             {x + .001, y + .001, z + .001}};
                    struct AcsGap gap;
                    assert(acs_clearance(&g, &p, (struct AcsRange){12, 13}, 1, &gap) == ACS_OK);
                    assert(gap.metres == 0);
                }
            }
        }
        g.links[i].max_angular_speed = 0;
        p = pose(0);
    }
}

static void test_cycle(void) {
    struct AcsCore s;
    struct AcsPose p = pose(1);
    assert(acs_init(&s, &rig, ref) == ACS_OK);
    assert(acs_step(&s, NULL, NULL, 0).status == ACS_NEED_SAMPLE);
    struct AcsAssessment a = step(&s, 0, 1, true);
    assert(a.decision == ACS_NO_THREAT && a.blocked && a.motion.direction == ACS_STOPPED);
    struct AcsCore failed = s;
    assert(acs_reset(&failed, &p, 1, false) == ACS_SELF_TEST_FAILED);
    assert(acs_reset(&failed, &p, 1, true) == ACS_STOP_REQUIRED);
    assert(acs_reset(&s, &p, 1, true) == ACS_OK && !s.blocked);
    a = step(&s, 1000, 2, false);
    assert(a.decision == ACS_NO_THREAT && !a.blocked && a.height.metres == 13);
    assert(a.motion.direction == ACS_ASCENDING && a.motion.acceleration == 1);
    assert(a.motion.has_acceleration && a.up.distance == .75 && a.down.distance == 0);
    p = pose(2.25);
    a = acs_step(&s, NULL, &p, 2.25);
    assert(a.motion.age == .25 && a.up.distance == 1 && a.motion.acceleration == 1);
    assert(a.horizon == 1.5);
    a = step(&s, 2250, 3, false);
    assert(a.decision == ACS_THREAT && a.blocked && a.hazards == ACS_UP_LIMIT);
    a = step(&s, 1000, 4, false);
    assert(a.decision == ACS_NO_THREAT && a.blocked && a.motion.direction == ACS_DESCENDING);
    assert(a.down.distance == 1.40625 && a.up.distance == 0);
    p = pose(4);
    assert(acs_reset(&s, &p, 4, true) == ACS_STOP_REQUIRED);
    a = step(&s, 1000, 5, false);
    assert(a.motion.direction == ACS_UNCERTAIN && a.blocked);
    p = pose(5);
    assert(acs_reset(&s, &p, 5, true) == ACS_STOP_REQUIRED);
    assert(step(&s, 1000, 6, true).blocked);
    p = pose(6);
    assert(acs_reset(&s, &p, 6, true) == ACS_OK);
    a = acs_step(&s, NULL, &p, 6.76);
    assert(a.status == ACS_STALE && a.decision == ACS_UNAVAILABLE && a.blocked);
    assert(acs_reset(&s, &p, 6.76, true) == ACS_STALE);
    assert(acs_step(&s, NULL, &p, 8).status == ACS_STALE);
    assert(step(&s, 1000, 9, true).status == ACS_LOST_REFERENCE);
}

static void test_hazards(void) {
    struct AcsCore s;
    struct AcsConfig c = rig;
    const struct AcsBox platform = {{.75, -.5, 12}, {1, .5, 16}};
    c.geometry.platform = &platform;
    c.up.reserve = 1.25;
    assert(acs_init(&s, &c, ref) == ACS_OK);
    struct AcsAssessment a = step(&s, 1000, 1, false);
    assert(a.up.distance == a.margins.up && a.hazards == (ACS_NEAR_PLATFORM | ACS_UP_LIMIT));
    assert(a.trip.hazards == a.hazards);
    assert(step(&s, 3000, 2, false).hazards == (ACS_BAD_AREA | ACS_NEAR_PLATFORM));
    c = rig;
    c.design_down = c.design_up = 0;
    c.motion.extra_speed_error = 2;
    assert(acs_init(&s, &c, ref) == ACS_OK);
    a = step(&s, 0, 1, false);
    assert(a.motion.direction == ACS_UNCERTAIN && a.up.speed == 2 && a.down.speed == 2);
    assert(a.up.distance == 2 && a.down.distance == 3 && !a.hazards);
    c.geometry.rollback = 1;
    assert(acs_init(&s, &c, ref) == ACS_OK);
    assert(step(&s, 0, 1, false).hazards == ACS_UP_LIMIT);
    c = rig;
    assert(acs_init(&s, &c, ref) == ACS_OK);
    assert(step(&s, -7000, 1, false).hazards == ACS_DOWN_LIMIT);
    assert(step(&s, -10000, 2, false).hazards == ACS_BAD_AREA);
    assert(acs_init(&s, &c, ref) == ACS_OK);
    assert(step(&s, 18000, 1, false).hazards == (ACS_UP_LIMIT | ACS_BAD_AREA));
    assert(step(&s, 18000, 2, true).margins.area == ACS_TOP);
    assert(step(&s, 15000, 3, false).hazards == ACS_DOWN_LIMIT);
    assert(step(&s, 0, 4, false).hazards == (ACS_DOWN_LIMIT | ACS_BAD_AREA));

    // Independent pose changes while the last vertical speed is zero.
    const struct AcsBox beam = {{1.45, -.5, 10.45}, {1.55, -.3, 10.55}};
    c.geometry.platform = &beam;
    c.geometry.links[0].max_angular_speed = .5;
    assert(acs_init(&s, &c, ref) == ACS_OK);
    a = step(&s, 0, 1, true);
    assert(a.decision == ACS_NO_THREAT);
    struct AcsPose p = pose(1);
    assert(acs_reset(&s, &p, 1, true) == ACS_OK);
    p.time = 1.25;
    p.angle[0] = (struct AcsRange){.4, .4};
    a = acs_step(&s, NULL, &p, 1.25);
    assert(a.motion.direction == ACS_STOPPED && a.gap.part == ACS_LINK_1);
    assert(a.hazards == ACS_NEAR_PLATFORM && a.blocked);
    assert(acs_reset(&s, &p, 1.25, true) == ACS_RESET_DENIED);
}

static void test_independent_stop(void) {
    struct AcsCore s;
    struct AcsConfig c = rig;
    const struct AcsBox wall = {{1.1, -.5, 10}, {2, .5, 16}};
    c.geometry.platform = &wall;
    c.geometry.extension_speed = .4;
    c.geometry.extra_time = .125;
    struct AcsPose p = pose(.25);
    struct AcsSample reading = sample(250, .25, false);
    assert(acs_init(&s, &c, ref) == ACS_OK);
    p.held_on_block = true;
    struct AcsAssessment a = acs_step(&s, &reading, &p, .25);
    assert(a.horizon == 1.125 && a.pose_horizon == .625);
    assert(a.hazards == 0 && fabs(a.gap.metres - .35) < 1e-12);
    // Removing the guarantee, even with identical measurements, restores
    // unrestricted extension over the whole stop.
    p.held_on_block = false;
    a = acs_step(&s, NULL, &p, .25);
    assert(a.pose_horizon == a.horizon && a.hazards == ACS_NEAR_PLATFORM);
    p.held_on_block = true;
    a = acs_step(&s, NULL, &p, .5);
    assert(a.pose_horizon == .875 && a.hazards == ACS_NEAR_PLATFORM);
    assert(acs_init(&s, &c, ref) == ACS_OK);
    p.time = 0;
    a = acs_step(&s, &reading, &p, .25);
    assert(a.pose_horizon == .875 && a.hazards == ACS_NEAR_PLATFORM);
    // The pose interlock must never truncate the late vertical sweep.
    const struct AcsBox ceiling = {{-.1, -.1, 13.5}, {.1, .1, 14}};
    c.geometry.platform = &ceiling;
    c.geometry.max_vertical_acceleration = 2;
    assert(acs_init(&s, &c, ref) == ACS_OK);
    p.time = .25;
    a = acs_step(&s, &reading, &p, .25);
    assert(a.hazards == ACS_NEAR_PLATFORM && a.gap.part == ACS_DRIVE);
    p.healthy = false;
    assert(acs_step(&s, NULL, &p, .25).status == ACS_SENSOR_FAULT);
}

static void test_time_windows(void) {
    struct AcsCore s;
    struct AcsConfig c = rig;
    c.up.deceleration = 1;
    c.geometry.extension_speed = .3;
    for (int sign = -1; sign <= 1; sign += 2) {
        // The beam is close in Z only at the start, and in X only late.
        const double z = 12 - sign * .25;
        const struct AcsBox beam = {{1.1, -.5, z - .01}, {2, .5, z + .01}};
        c.geometry.platform = &beam;
        c.geometry.max_vertical_acceleration = 0;
        assert(acs_init(&s, &c, ref) == ACS_OK);
        assert(direct_step(&s, sign * 250, .25, false).hazards == ACS_NEAR_PLATFORM);
        c.geometry.max_vertical_acceleration = 1;
        assert(acs_init(&s, &c, ref) == ACS_OK);
        struct AcsAssessment a = direct_step(&s, sign * 250, .25, false);
        assert(a.decision == ACS_NO_THREAT && a.gap.metres > .25);
        // Place a small obstacle on a feasible path, including between
        // window endpoints. Travel at 1 m/s for .5 s then brake at 1 m/s².
        for (int i = 0; i <= 30; ++i) {
            double t = i / 20., brake = fmax(0, t - .5);
            double x = .5 + .3 * t, h = 12 + sign * (.25 + t - .5 * brake * brake);
            const struct AcsBox target = {{x, -.1, h}, {x + .01, .1, h + .01}};
            c.geometry.platform = &target;
            assert(acs_init(&s, &c, ref) == ACS_OK);
            a = direct_step(&s, sign * 250, .25, false);
            assert(a.hazards & ACS_NEAR_PLATFORM);
            assert(a.gap.metres == 0);
        }
    }
    c = rig;
    c.geometry.max_vertical_acceleration = NAN;
    assert(acs_init(&s, &c, ref) == ACS_BAD_GEOMETRY);
    c.geometry.max_vertical_acceleration = 1;
    assert(acs_init(&s, &c, ref) == ACS_BAD_CONFIG);
    c.down.deceleration = 3;
    c.geometry.max_vertical_acceleration = 2;
    assert(acs_init(&s, &c, ref) == ACS_BAD_CONFIG);
    c.geometry.max_vertical_acceleration = DBL_MAX;
    c.geometry.extra_time = 5;
    assert(acs_init(&s, &c, ref) == ACS_OK);
    assert(direct_step(&s, 250, .25, false).status == ACS_OVERFLOW);
}

static void test_faults(void) {
    struct AcsCore s;
    struct AcsConfig c = rig;
    c.bounds_confirmed = false;
    assert(acs_init(&s, &c, ref) == ACS_BAD_CONFIG);
    assert(step(&s, 0, 1, true).decision == ACS_UNAVAILABLE);
    c = rig;
    c.down.deceleration = 0;
    assert(acs_init(&s, &c, ref) == ACS_NO_BRAKING);
    c = rig;
    c.up.deceleration = 0;
    assert(acs_init(&s, &c, ref) == ACS_NO_BRAKING);
    c = rig;
    c.design_up = 5;
    assert(acs_init(&s, &c, ref) == ACS_NO_WORKSPACE);
    c = rig;
    c.geometry.links[1].radius = 0;
    assert(acs_init(&s, &c, ref) == ACS_BAD_GEOMETRY);
    c = rig;
    c.zones.h[4] = 41;
    assert(acs_init(&s, &c, ref) == ACS_OUT_OF_RANGE);
    c = rig;
    c.height.reference_height = 13;
    assert(acs_init(&s, &c, ref) == ACS_BAD_CONFIG);
    c = rig;
    c.encoder.modulus = 1024;
    assert(acs_init(&s, &c, ref) == ACS_SENSOR_FAULT);
    c = rig;
    c.height.table = NULL;
    c.height.table_count = 0;
    c.height.lines = 10;
    c.height.first_diameter = .8;
    c.height.rope_diameter = .02;
    c.height.reference_turns = 50;
    c.height.layer_ends = (const double[]){100, 200};
    c.height.layer_count = 2;
    assert(acs_init(&s, &c, ref) == ACS_OK);
    assert(step(&s, 1000, 1, false).height.metres > 12);
    c.height.reference_turns = 1;
    assert(acs_init(&s, &c, ref) == ACS_OUT_OF_RANGE);
    c.height.reference_turns = 199;
    assert(acs_init(&s, &c, ref) == ACS_OUT_OF_RANGE);
    c.height.first_diameter = DBL_MAX / 4;
    assert(acs_init(&s, &c, ref) == ACS_OUT_OF_RANGE);
    c.height.reference_turns = 0;
    assert(acs_init(&s, &c, ref) == ACS_OUT_OF_RANGE);
    c = rig;
    assert(acs_init(&s, &c, ref) == ACS_OK);
    assert(step(&s, -12001, 1, false).status == ACS_OUT_OF_RANGE);
    assert(step(&s, 0, 2, true).status == ACS_LOST_REFERENCE);
    assert(acs_init(&s, &c, ref) == ACS_OK);
    assert(step(&s, 1000, 1, true).status == ACS_INCONSISTENT_STOP);
    assert(step(&s, 1000, 1, true).status == ACS_BAD_TIME);
    assert(acs_init(&s, &c, ref) == ACS_OK);
    struct AcsSample reading = sample(0, 1, true);
    struct AcsPose p = pose(1);
    assert(acs_step(&s, &reading, &p, .9).status == ACS_BAD_TIME);
    assert(acs_init(&s, &c, ref) == ACS_OK);
    reading.healthy = false;
    assert(acs_step(&s, &reading, &p, 1).status == ACS_SENSOR_FAULT);
    assert(acs_init(&s, &c, ref) == ACS_OK);
    assert(step(&s, 0, 1, true).status == ACS_OK);
    assert(acs_step(&s, NULL, NULL, 1).status == ACS_SENSOR_FAULT);
    assert(acs_step(&s, NULL, &p, .9).status == ACS_BAD_TIME);
    assert(acs_init(&s, &c, ref) == ACS_OK);
    assert(step(&s, 0, 1, true).status == ACS_OK);
    p.time = .9;
    assert(acs_step(&s, NULL, &p, 1).status == ACS_BAD_TIME);
    p.time = 1.6;
    assert(acs_step(&s, NULL, &p, 1).status == ACS_BAD_TIME);
    reading = sample(0, 2, true);
    p.time = 1;
    assert(acs_step(&s, &reading, &p, 2).status == ACS_STALE);
    p.time = 2;
    p.angle[1].lo = NAN;
    assert(acs_step(&s, NULL, &p, 2).status == ACS_SENSOR_FAULT);
}

void test_collision(void) {
    test_deadline();
    test_trip_history();
    test_design_uncertainty();
    test_geometry();
    test_link_sweep();
    test_cycle();
    test_hazards();
    test_independent_stop();
    test_time_windows();
    test_faults();
}

static void test_geometry_failures(void) {
    struct AcsGeometry g = rig.geometry;
    struct AcsPose p = pose(0);
    const struct AcsRange h = {12, 12};
    struct AcsGap gap;
    assert(acs_clearance(NULL, &p, h, 0, &gap) == ACS_BAD_GEOMETRY);
    assert(acs_clearance(&g, &p, h, 0, NULL) == ACS_BAD_GEOMETRY);
    assert(acs_clearance(&g, &p, h, -1, &gap) == ACS_BAD_GEOMETRY);
    assert(acs_clearance(&g, &p, (struct AcsRange){12, 11}, 0, &gap) == ACS_BAD_GEOMETRY);
    assert(acs_clearance(&g, NULL, h, 0, &gap) == ACS_SENSOR_FAULT);
    p.healthy = false;
    assert(acs_clearance(&g, &p, h, 0, &gap) == ACS_SENSOR_FAULT);
    p = pose(-1);
    assert(acs_clearance(&g, &p, h, 0, &gap) == ACS_SENSOR_FAULT);
    p = pose(0);
    p.angle[0].lo = -4;
    assert(acs_clearance(&g, &p, h, 0, &gap) == ACS_SENSOR_FAULT);
    p.angle[0].hi = NAN;
    assert(acs_clearance(&g, &p, h, 0, &gap) == ACS_SENSOR_FAULT);
    p.angle[0] = (struct AcsRange){-2.5, -2};
    p.angle[1] = (struct AcsRange){2, 2.5};
    assert(acs_clearance(&g, &p, h, 0, &gap) == ACS_OK);
    g.links[1].max_angular_speed = 1;
    assert(acs_clearance(&g, &p, h, 1, &gap) == ACS_OK);
    p = pose(0);
    const struct AcsBox invalid[] = {{{NAN, 0, 0}, {1, 1, 1}}, {{0, 0, 0}, {1, NAN, 1}},
                                     {{0, 0, 0}, {1, 1, NAN}}, {{1, 0, 0}, {1, 1, 1}},
                                     {{0, 1, 0}, {1, 1, 1}},   {{0, 0, 1}, {1, 1, 1}}};
    for (size_t i = 0; i < sizeof(invalid) / sizeof(*invalid); ++i) {
        g.platform = &invalid[i];
        assert(acs_clearance(&g, &p, h, 0, &gap) == ACS_BAD_GEOMETRY);
    }
    // Change one field at a time so an unrelated failure cannot satisfy the test.
#define REJECT_GEOMETRY(field, value)                                                              \
    do {                                                                                           \
        g = rig.geometry;                                                                          \
        g.field = (value);                                                                         \
        assert(acs_clearance(&g, &p, h, 0, &gap) == ACS_BAD_GEOMETRY);                             \
    } while (0)
    REJECT_GEOMETRY(drive, invalid[0]);
    REJECT_GEOMETRY(platform, NULL);
    REJECT_GEOMETRY(elevator_half.x, NAN);
    REJECT_GEOMETRY(elevator_half.x, 0);
    REJECT_GEOMETRY(elevator_half.y, 0);
    REJECT_GEOMETRY(elevator_half.z, 0);
    REJECT_GEOMETRY(clearance, -1);
    REJECT_GEOMETRY(extension_speed, -1);
    REJECT_GEOMETRY(lateral_sway, -1);
    REJECT_GEOMETRY(extra_time, -1);
    REJECT_GEOMETRY(rollback, -1);
    REJECT_GEOMETRY(max_age, -1);
    REJECT_GEOMETRY(links[1].pivot.x, NAN);
    REJECT_GEOMETRY(links[1].length, -1);
    REJECT_GEOMETRY(links[1].length, 0);
    REJECT_GEOMETRY(links[1].radius, NAN);
    REJECT_GEOMETRY(links[1].max_angular_speed, -1);
#undef REJECT_GEOMETRY
    g = rig.geometry;
    g.extension_speed = DBL_MAX;
    assert(acs_clearance(&g, &p, h, 2, &gap) == ACS_OVERFLOW);
    g = rig.geometry;
    g.links[0].pivot.x = DBL_MAX;
    assert(acs_clearance(&g, &p, h, 0, &gap) == ACS_OVERFLOW);
    g = rig.geometry;
    g.elevator_half.x = DBL_MAX;
    p.extension.hi = DBL_MAX;
    assert(acs_clearance(&g, &p, h, 0, &gap) == ACS_OVERFLOW);
    const struct AcsBox extreme = {{DBL_MAX * .9, DBL_MAX * .9, 0}, {DBL_MAX, DBL_MAX, 1}};
    g = rig.geometry;
    p = pose(0);
    g.platform = &extreme;
    assert(acs_clearance(&g, &p, h, 0, &gap) == ACS_OVERFLOW);
}

void test_diagnostics(void) {
    test_geometry_failures();
    struct AcsCore s;
    struct AcsConfig c = rig;
    assert(acs_init(NULL, &c, ref) == ACS_BAD_CONFIG);
    assert(acs_init(&s, NULL, ref) == ACS_BAD_CONFIG);
    assert(acs_step(NULL, NULL, NULL, 0).blocked);
#define REJECT_CONFIG(field, value)                                                                \
    do {                                                                                           \
        c = rig;                                                                                   \
        c.field = (value);                                                                         \
        assert(acs_init(&s, &c, ref) == ACS_BAD_CONFIG);                                           \
    } while (0)
    REJECT_CONFIG(zones.h[2], 10);
    REJECT_CONFIG(cycle_delay, -1);
    REJECT_CONFIG(cycle_delay, 0);
    REJECT_CONFIG(design_down, -1);
    REJECT_CONFIG(design_up, NAN);
    REJECT_CONFIG(min_sample_interval, -1);
    REJECT_CONFIG(min_sample_interval, 1.6);
    REJECT_CONFIG(output_delay, NAN);
    REJECT_CONFIG(motion.max_age, -1);
    REJECT_CONFIG(motion.acceleration_bound, -1);
    REJECT_CONFIG(motion.extra_speed_error, NAN);
    REJECT_CONFIG(encoder.time_error, .01);
#undef REJECT_CONFIG
    c = rig;
    c.motion.time_error = c.encoder.time_error = .1;
    c.motion.max_age = .05;
    assert(acs_init(&s, &c, ref) == ACS_BAD_CONFIG);
    c.motion.max_age = .5;
    c.geometry.max_age = .05;
    assert(acs_init(&s, &c, ref) == ACS_BAD_GEOMETRY);
    c = rig;
    c.geometry.rollback = DBL_MAX;
    assert(acs_init(&s, &c, ref) == ACS_OVERFLOW);
    c = rig;
    c.min_sample_interval = .125;
    c.height_error = DBL_MAX;
    assert(acs_init(&s, &c, ref) == ACS_OVERFLOW);
    c = rig;
    assert(acs_init(&s, &c, ref) == ACS_OK);
    assert(acs_step(&s, NULL, NULL, NAN).status == ACS_BAD_TIME);
    assert(acs_init(&s, &c, ref) == ACS_OK);
    struct AcsPose p = pose(1);
    p.healthy = false;
    struct AcsSample reading = sample(0, 1, true);
    assert(acs_step(&s, &reading, &p, 1).status == ACS_SENSOR_FAULT);
    p = pose(NAN);
    assert(acs_step(&s, NULL, &p, 1).status == ACS_BAD_TIME);
    // A very small interval can overflow acceleration or braking distance
    // even when height, rate and velocity are all individually representable.
    c.encoder.max_rate = 1e162;
    assert(acs_init(&s, &c, ref) == ACS_OK);
    assert(step(&s, 0, 1e-159, false).status == ACS_OK);
    assert(step(&s, 1, 2e-159, false).status == ACS_OVERFLOW);
    assert(acs_init(&s, &c, ref) == ACS_OK);
    assert(step(&s, 1, 1e-159, false).status == ACS_OVERFLOW);
    assert(acs_init(&s, &c, ref) == ACS_OK);
    assert(step(&s, -1, 1e-159, false).status == ACS_OVERFLOW);
    c = rig;
    c.geometry.extra_time = DBL_MAX;
    c.up.deceleration = 1e-308;
    c.design_up = 0;
    assert(acs_init(&s, &c, ref) == ACS_OK);
    assert(step(&s, 1000, 1, false).status == ACS_OVERFLOW);
}

// Exercise overflow of a sum of finite terms separately from overflow in
// the sensor, speed or braking model. Use a large time scale to keep v finite.
void test_extreme_ranges(void) {
    const struct AcsKnot extreme[] = {{-1, 0}, {0, DBL_MAX}};
    struct AcsCore s;
    struct AcsConfig c = rig;
    c.height.table = extreme;
    c.height.table_count = 2;
    c.height.reference_height = DBL_MAX;
    c.zones = (struct AcsZones){.h = {1, 5e307, 8e307, 1e308, 1.7e308}};
    c.height_error = 1e300;
    c.min_sample_interval = 1e160;
    c.encoder.max_interval = 1e160;
    c.encoder.max_rate = 1e-156;
    assert(acs_init(&s, &c, ref) == ACS_OK);
    assert(step(&s, 0, 1e160, false).status == ACS_OVERFLOW);
    c.height_error = 0;
    c.geometry.rollback = 1e300;
    assert(acs_init(&s, &c, ref) == ACS_OK);
    assert(step(&s, 0, 1e160, false).status == ACS_OVERFLOW);
    c.geometry.rollback = 2e307;
    c.down.deceleration = 1e-12;
    c.design_down = 0;
    assert(acs_init(&s, &c, ref) == ACS_OK);
    assert(step(&s, -1000, 1e160, false).status == ACS_OVERFLOW);
}
