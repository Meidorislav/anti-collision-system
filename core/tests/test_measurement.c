#include "acs.h"
#include <assert.h>
#include <float.h>
#include <math.h>

static struct AcsSample reading(uint32_t raw, double time) {
    return (struct AcsSample){raw, time, true, false};
}

void test_encoder(void) {
    struct AcsEncoder e;
    struct AcsEncoderConfig c = {.modulus = 16, .max_rate = 4, .max_interval = 2};
    assert(acs_encoder_bind(&e, c, reading(14, 0), 100) == ACS_OK);
    assert(acs_encoder_update(&e, reading(2, 1)) == ACS_OK && e.counts == 104);
    assert(acs_encoder_update(&e, reading(15, 2)) == ACS_OK && e.counts == 101);
    assert(acs_encoder_update(&e, reading(7, 4)) == ACS_AMBIGUOUS_WRAP);
    assert(acs_encoder_update(&e, reading(8, 5)) == ACS_LOST_REFERENCE);
    // Exhaustive comparison to all admissible integer displacements for a small timer.
    for (unsigned from = 0; from < 16; ++from) {
        for (unsigned to = 0; to < 16; ++to) {
            for (int limit = 1; limit <= 16; ++limit) {
                c.max_rate = limit;
                int matches = 0, expected = 0;
                for (int d = -limit; d <= limit; ++d)
                    if ((from + d + 16) % 16 == to) {
                        ++matches;
                        expected = d;
                    }
                assert(acs_encoder_bind(&e, c, reading(from, 0), 0) == ACS_OK);
                enum AcsStatus result = acs_encoder_update(&e, reading(to, 1));
                if (matches == 1)
                    assert(result == ACS_OK && e.counts == expected);
                else
                    assert(result == (matches ? ACS_AMBIGUOUS_WRAP : ACS_RATE_EXCEEDED));
            }
        }
    }
    c.modulus = UINT64_C(1) << 32;
    assert(acs_encoder_bind(&e, c, reading(UINT32_MAX, 0), 0) == ACS_OK);
    assert(acs_encoder_update(&e, reading(0, 1)) == ACS_OK && e.counts == 1);
    assert(acs_encoder_update(&e, reading(UINT32_MAX, 2)) == ACS_OK && e.counts == 0);
    assert(acs_encoder_bind(&e, c, reading(0, 1), INT64_MIN) == ACS_OK);
    assert(acs_encoder_update(&e, reading(UINT32_MAX, 2)) == ACS_OVERFLOW);
    assert(acs_encoder_bind(&e, c, reading(0, 1), INT64_MAX) == ACS_OK);
    assert(acs_encoder_update(&e, reading(1, 2)) == ACS_OVERFLOW);
    assert(acs_encoder_bind(&e, c, reading(0, 1), 0) == ACS_OK);
    assert(acs_encoder_update(&e, reading(0, 3.01)) == ACS_STALE);
    assert(acs_encoder_bind(&e, c, reading(0, 1), 0) == ACS_OK);
    assert(acs_encoder_update(&e, reading(0, 1)) == ACS_BAD_TIME);
    c.modulus = 16;
    assert(acs_encoder_bind(&e, c, reading(16, 0), 0) == ACS_SENSOR_FAULT);
    assert(acs_encoder_bind(&e, c, reading(0, -1), 0) == ACS_BAD_TIME);
    c.time_error = .125;
    c.max_rate = 7;
    assert(acs_encoder_bind(&e, c, reading(0, 0), 0) == ACS_OK);
    assert(acs_encoder_update(&e, reading(8, 1)) == ACS_AMBIGUOUS_WRAP);
    assert(acs_encoder_bind(&e, c, reading(0, 0), 0) == ACS_OK);
    assert(acs_encoder_update(&e, reading(0, .25)) == ACS_BAD_TIME);
    c.modulus = 1;
    assert(acs_encoder_bind(&e, c, reading(0, 0), 0) == ACS_BAD_CONFIG);
}

void test_motion(void) {
    struct AcsMotion m;
    struct AcsHeight a = {1, .01, 1, ACS_OK}, b = {2, .02, 1.5, ACS_OK};
    struct AcsMotionConfig c = {
        .max_age = .5, .time_error = .01, .acceleration_bound = 2, .extra_speed_error = .1};
    assert(acs_motion(c, a, b, 1.75, false, &m) == ACS_OK);
    assert(m.direction == ACS_ASCENDING && m.speed == 2 && m.age == .26);
    assert(fabs(m.error - (.07 / .48 + .52 + .1)) < 1e-12);
    assert(acs_motion(c, a, b, 1.75, true, &m) == ACS_INCONSISTENT_STOP);
    assert(acs_motion(c, a, b, 2, false, &m) == ACS_STALE);
    assert(acs_motion(c, a, b, 1.25, false, &m) == ACS_BAD_TIME);
    b.metres = 0;
    assert(acs_motion(c, a, b, 1.5, false, &m) == ACS_OK && m.direction == ACS_DESCENDING);
    b.metres = 1.01;
    assert(acs_motion(c, a, b, 1.5, false, &m) == ACS_OK && m.direction == ACS_UNCERTAIN);
    assert(acs_motion(c, a, b, 1.5, true, &m) == ACS_OK && m.direction == ACS_STOPPED);
    b.metres = DBL_MAX;
    assert(acs_motion(c, a, b, 1.5, false, &m) == ACS_OVERFLOW);
    b.time = 1.01;
    assert(acs_motion(c, a, b, 1.5, false, &m) == ACS_BAD_TIME);
    b.status = ACS_STALE;
    assert(acs_motion(c, a, b, 1.5, false, &m) == ACS_SENSOR_FAULT);
    c.time_error = -1;
    assert(acs_motion(c, a, b, 1.5, false, &m) == ACS_BAD_CONFIG);
}

void test_limits(void) {
    struct AcsZones z = {
        .h = {2, 15, 19, 25, 36}, .error = {.1, .2, .3, .4, .5}, .minimum = {1, 3, 5, 10}};
    struct AcsMargins m;
    assert(acs_margins(&z, 10, .05, &m) == ACS_OK && m.area == ACS_BOTTOM);
    assert(fabs(m.down - 7.85) < 1e-12 && fabs(m.up - 4.75) < 1e-12);
    assert(acs_margins(&z, 25.5, .1, &m) == ACS_OK && m.area == ACS_FORBIDDEN);
    assert(acs_margins(&z, 35.4, .1, &m) == ACS_OK && m.area == ACS_OUT_OF_BOUNDS);
    assert(acs_margins(&z, DBL_MAX, DBL_MAX, &m) == ACS_OVERFLOW);
    z.minimum[1] = 3.51;
    assert(!acs_zones_valid(&z));
    z.minimum[1] = 0;
    z.error[1] = 3.8;
    assert(!acs_zones_valid(&z));
    assert(acs_check(32.25, -1, 7.2, .05, 1, 2, 15, 19, 25, 36) == ACS_LOWER);
    assert(acs_check(32.25, -1, 7.199, .05, 1, 2, 15, 19, 25, 36) == ACS_CLEAR);
    assert(acs_check(11, 2, 0, 0, 1, 2, 15, 19, 25, 36) == ACS_INVALID);
    assert(acs_check(11, 0, 0, NAN, 1, 2, 15, 19, 25, 36) == ACS_INVALID);
    assert(acs_check(11, 0, 0, 0, 1.7, 2, 15, 19, 25, 36) == ACS_CLEAR);
    struct AcsStop stop;
    const struct AcsBrake b = {
        .brake_delay = .25, .acceleration = 2, .deceleration = 4, .reserve = .25};
    assert(acs_stop(b, 3, .25, &stop) == ACS_OK);
    assert(stop.peak == 4 && stop.delay == .5 && stop.delay_distance == 1.75);
    assert(stop.brake_distance == 2 && stop.distance == 4 && stop.time == 1.5);
    assert(acs_stop(b, DBL_MAX, 1, &stop) == ACS_OVERFLOW);
    assert(acs_stop(b, 0, -1, &stop) == ACS_BAD_CONFIG);
}

void test_invalid_inputs(void) {
    const struct AcsSample ref = reading(0, 0);
    struct AcsEncoder e;
    struct AcsEncoderConfig cfg = {16, 8, 2, 0};
    assert(acs_encoder_bind(NULL, cfg, ref, 0) == ACS_BAD_CONFIG);
    assert(acs_encoder_update(NULL, ref) == ACS_LOST_REFERENCE);
    const struct AcsEncoderConfig invalid[] = {{UINT64_MAX, 8, 2, 0}, {16, -1, 2, 0},
                                               {16, 0, 2, 0},         {16, 8, NAN, 0},
                                               {16, 8, 2, -1},        {16, 8, 2, 1}};
    for (size_t i = 0; i < sizeof(invalid) / sizeof(*invalid); ++i)
        assert(acs_encoder_bind(&e, invalid[i], ref, 0) == ACS_BAD_CONFIG);
    assert(acs_encoder_bind(&e, cfg, (struct AcsSample){0}, 0) == ACS_SENSOR_FAULT);
    assert(acs_encoder_bind(&e, cfg, ref, 0) == ACS_OK);
    assert(acs_encoder_update(&e, reading(16, 1)) == ACS_SENSOR_FAULT);
    assert(acs_encoder_bind(&e, cfg, ref, 0) == ACS_OK);
    assert(acs_encoder_update(&e, reading(1, NAN)) == ACS_BAD_TIME);
    cfg.max_rate = DBL_MAX;
    assert(acs_encoder_bind(&e, cfg, ref, 0) == ACS_OK);
    assert(acs_encoder_update(&e, reading(0, 2)) == ACS_AMBIGUOUS_WRAP);

    const struct AcsHeight a = {1, 0, 0, ACS_OK}, b = {2, 0, 1, ACS_OK};
    const struct AcsMotionConfig c = {1, 0, 1, 0};
    struct AcsMotion m;
    assert(acs_motion(c, a, b, 1, false, NULL) == ACS_BAD_CONFIG);
    assert(acs_motion(c, a, b, NAN, false, &m) == ACS_BAD_TIME);
    assert(acs_motion(c, a, a, 1, false, &m) == ACS_BAD_TIME);
    const struct AcsMotionConfig bad_config[] = {{-1, 0, 1, 0}, {1, 0, -1, 0}, {1, 0, 1, NAN}};
    for (size_t i = 0; i < sizeof(bad_config) / sizeof(*bad_config); ++i)
        assert(acs_motion(bad_config[i], a, b, 1, false, &m) == ACS_BAD_CONFIG);
    const struct AcsHeight bad_height[] = {
        {0, 0, 0, ACS_STALE}, {-1, 0, 0, ACS_OK}, {1, -1, 0, ACS_OK}};
    for (size_t i = 0; i < sizeof(bad_height) / sizeof(*bad_height); ++i) {
        assert(acs_motion(c, bad_height[i], b, 1, false, &m) == ACS_SENSOR_FAULT);
        assert(acs_motion(c, a, bad_height[i], 1, false, &m) == ACS_SENSOR_FAULT);
    }
    const struct AcsHeight bad_time = {1, 0, NAN, ACS_OK};
    assert(acs_motion(c, bad_time, b, 1, false, &m) == ACS_BAD_TIME);
    assert(acs_motion(c, a, bad_time, 1, false, &m) == ACS_BAD_TIME);

    struct AcsStop stop;
    const struct AcsBrake brakes[] = {{-1, 1, 1, 0}, {0, -1, 1, 0}, {0, 1, 1, -1}};
    for (size_t i = 0; i < sizeof(brakes) / sizeof(*brakes); ++i)
        assert(acs_stop(brakes[i], 1, 1, &stop) == ACS_BAD_CONFIG);
    assert(acs_stop(brakes[0], 1, 1, NULL) == ACS_BAD_CONFIG);
    assert(acs_distance(1, 1, 0, NAN, 0) == -1);
    assert(acs_distance(1e-10, 0, 0, DBL_TRUE_MIN, 0) == -1);

    struct AcsZones z = {.h = {2, 15, 19, 25, 36}};
    struct AcsMargins margin;
    assert(!acs_zones_valid(NULL));
    assert(!acs_valid(2, 15, 19, 25, 36, 0));
    assert(acs_margins(&z, 12, 0, NULL) == ACS_BAD_CONFIG);
    assert(acs_margins(&z, -1, 0, &margin) == ACS_BAD_CONFIG);
    z.minimum[1] = -1;
    assert(acs_margins(&z, 12, 0, &margin) == ACS_BAD_CONFIG);
    z.error[0] = -1;
    assert(!acs_zones_valid(&z));
    z.h[0] = z.error[0] = DBL_MAX;
    assert(!acs_zones_valid(&z));
    assert(acs_check(11, 0, 0, 0, -1, 2, 15, 19, 25, 36) == ACS_INVALID);
    assert(acs_check(11, -2, 0, 0, 1, 2, 15, 19, 25, 36) == ACS_INVALID);
    assert(acs_check(30, 0, 0, 0, 2, 2, 15, 19, 25, 36) == ACS_CLEAR);
    assert(acs_check(11, 0, 0, 0, 1, 2, 15, 15.5, 25, 36) == ACS_INVALID);
}
