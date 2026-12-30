#include "acs.h"
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stddef.h>

static const struct AcsHeightConfig example = {
    .counts_per_turn = 4096,
    .gear_ratio = 1,
    .count_sign = 1,
    .lines = 10,
    .first_diameter = 0.80,
    .rope_diameter = 0.02,
    .layer_ends = (const double[]){10, 20},
    .layer_count = 2,
    .reference_count = 10000,
    .reference_height = 12,
    .reference_turns = 9.5,
};

static void check_height(double actual, double expected) {
    assert(fabs(actual - expected) < 1e-12);
}

static void test_fractional_limits(void) {
    const double pi = 3.141592653589793;
    struct AcsHeightConfig c = example;
    c.layer_ends = (const double[]){10, 10.1};
    c.reference_turns = 9.3;
    c.gear_ratio = 1.25;
    // At +4096 counts, 9.3 + 0.8 rounds above 10.1 in binary64.
    const double full = 12 + pi * (0.7 * 0.80 + 0.1 * 0.84) / 10;
    check_height(acs_height_at(&c, 14095), full - pi * 0.84 / (10 * 5120));
    check_height(acs_height_at(&c, 14096), full);
    assert(acs_height_at(&c, 14097) == -1);
    c.count_sign = -1;
    check_height(acs_height_at(&c, 5904), full);
    assert(acs_height_at(&c, 5903) == -1);

    // At -35 counts, 0.028 - 35 / 1000 / 1.25 rounds below zero.
    c.counts_per_turn = 1000;
    c.count_sign = 1;
    c.reference_turns = 0.028;
    const double empty = 12 - pi * 0.028 * 0.80 / 10;
    check_height(acs_height_at(&c, 9966), empty + pi * 0.80 / (10 * 1250));
    check_height(acs_height_at(&c, 9965), empty);
    assert(acs_height_at(&c, 9964) == -1);

    // A real overshoot smaller than half a count still exceeds roundoff.
    c.reference_turns = 0.0279;
    assert(acs_height_at(&c, 9965) == -1);
    // Never adjust an invalid calibration, even one representable step out.
    c.reference_turns = nextafter(10.1, INFINITY);
    assert(acs_height_at(&c, 10000) == -1);
}

static void test_precision_limits(void) {
    // Stress binary64 resolution: at 2^50 the spacing is 0.25 turns.
    const double base = 0x1p50;
    struct AcsHeightConfig c = example;
    c.layer_ends = (const double[]){base, base + 0.25};
    c.reference_turns = base;
    c.counts_per_turn = 2;
    assert(acs_height_at(&c, 10001) == -1); // Half a count beyond the limit.
    c.counts_per_turn = 4;
    check_height(acs_height_at(&c, 10001), 12 + acos(-1.0) * 0.84 * 0.25 / 10);
    assert(acs_height_at(&c, 10002) == -1); // One full count beyond the limit.
    c.counts_per_turn = 4096;
    assert(acs_height_at(&c, 10001) == -1); // Cannot represent the movement.
}

static void test_invalid_parameters(void) {
    const double invalid[] = {-1, NAN, INFINITY, -INFINITY};
    for (size_t i = 0; i < sizeof invalid / sizeof *invalid; ++i) {
        const double x = invalid[i];
        struct AcsHeightConfig c = example;
        c.gear_ratio = x;
        assert(acs_height_at(&c, 10000) == -1);
        c = example;
        c.first_diameter = x;
        assert(acs_height_at(&c, 10000) == -1);
        c = example;
        c.rope_diameter = x;
        assert(acs_height_at(&c, 10000) == -1);
        c = example;
        c.reference_height = x;
        assert(acs_height_at(&c, 10000) == -1);
        c = example;
        c.reference_turns = x;
        assert(acs_height_at(&c, 10000) == -1);
        c = example;
        c.layer_ends = (const double[]){x, 20};
        assert(acs_height_at(&c, 10000) == -1);
        c.layer_ends = (const double[]){10, x};
        assert(acs_height_at(&c, 10000) == -1);
        assert(acs_height(0, 4096, 10, x, .02, 10) == -1);
        assert(acs_height(0, 4096, 10, .80, .02, x) == -1);
    }

    struct AcsHeightConfig c = example;
    c.lines = 0;
    assert(acs_height_at(&c, 10000) == -1);
    c.lines = -1;
    assert(acs_height_at(&c, 10000) == -1);
    c = example;
    c.counts_per_turn = -1;
    assert(acs_height_at(&c, 10000) == -1);
    c = example;
    c.first_diameter = 0;
    assert(acs_height_at(&c, 10000) == -1);
    assert(acs_height(0, 4096, 10, 0, .02, 10) == -1);
    c = example;
    c.reference_height = 0;
    check_height(acs_height_at(&c, 10000), 0);
    assert(acs_height_at(&c, 9999) == -1);
    c = example;
    c.rope_diameter = DBL_MAX;
    assert(acs_height_at(&c, 10000) == -1); // Second diameter overflows.
    c = example;
    c.first_diameter = DBL_MAX;
    assert(acs_height_at(&c, 12048) == -1); // Rope length overflows.
}

static void test_many_layers(void) {
    enum { layers = 1024 };
    double ends[layers];
    for (size_t i = 0; i < layers; ++i)
        ends[i] = i + 1;
    struct AcsHeightConfig c = example;
    c.layer_count = layers;
    c.layer_ends = ends;
    c.gear_ratio = 0.5;
    c.reference_turns = 0;
    c.reference_count = 0;
    // One turn per layer. Sum the diameters as an arithmetic progression.
    const double mean_diameter = c.first_diameter + (layers - 1) * c.rope_diameter;
    const double full = 12 + acos(-1.0) * layers * mean_diameter / c.lines;
    const int32_t count = 2048 * layers;
    assert(fabs(acs_height_at(&c, count) - full) < 1e-10);
    assert(acs_height_at(&c, count + 1) == -1);
    c.reference_height = full;
    c.reference_count = count;
    c.reference_turns = layers;
    assert(fabs(acs_height_at(&c, 0) - 12) < 1e-10);
    assert(acs_height_at(&c, -1) == -1);
}

static void test_three_layers(void) {
    const double pi = 3.141592653589793;
    const double ends[] = {10, 20, 30};
    struct AcsHeightConfig c = example;
    c.layer_ends = ends;
    c.layer_count = 3;

    // 9.5 -> 20.5 turns: half a turn, ten full turns, half a turn.
    const int32_t at_20 = 10000 + 10 * 4096 + 2048;
    const double height_20 = 12 + pi * (0.5 * 0.80 + 10 * 0.84) / 10;
    const double height_20_5 = height_20 + pi * 0.5 * 0.88 / 10;
    check_height(acs_height_at(&c, at_20 - 1), height_20 - pi * 0.84 / 40960);
    check_height(acs_height_at(&c, at_20), height_20);
    check_height(acs_height_at(&c, at_20 + 1), height_20 + pi * 0.88 / 40960);
    check_height(acs_height_at(&c, 55056), height_20_5);

    c.reference_count = 55056;
    c.reference_turns = 20.5;
    c.reference_height = height_20_5;
    check_height(acs_height_at(&c, 10000), 12);
    check_height(acs_height_at(&c, at_20), height_20);
}

static void test_layer_limits(void) {
    const double pi = 3.141592653589793;
    struct AcsHeightConfig c = example;
    c.layer_count = 1;
    check_height(acs_height_at(&c, 12048), 12 + pi * 0.40 / 10);
    assert(acs_height_at(&c, 12049) == -1);

    // Four unequal layers, including a fractional boundary.
    double ends[] = {1, 3.5, 5, 9};
    c.layer_ends = ends;
    c.layer_count = 4;
    c.reference_count = 0;
    c.reference_turns = 0;
    const double total = 0.80 + 2.5 * 0.84 + 1.5 * 0.88 + 4 * 0.92;
    check_height(acs_height_at(&c, 9 * 4096), 12 + pi * total / 10);
    assert(acs_height_at(&c, 9 * 4096 + 1) == -1);
    assert(acs_height_at(&c, -1) == -1);

    // Malformed layers invalidate the whole configuration, even if unused.
    ends[2] = ends[1];
    assert(acs_height_at(&c, 0) == -1);
    ends[2] = 3;
    assert(acs_height_at(&c, 0) == -1);
    ends[2] = NAN;
    assert(acs_height_at(&c, 0) == -1);
    ends[2] = 5;
    ends[3] = INFINITY;
    assert(acs_height_at(&c, 0) == -1);
    c.layer_count = 0;
    assert(acs_height_at(&c, 0) == -1);
    c.layer_count = 1;
    c.layer_ends = NULL;
    assert(acs_height_at(&c, 0) == -1);
}

void test_height(void) {
    test_fractional_limits();
    test_precision_limits();
    test_invalid_parameters();
    test_many_layers();
    test_three_layers();
    test_layer_limits();

    // TS 4.3.1: half a turn on each layer, then rewind over the same turns.
    const double first_half = 0.125663706143592;
    const double second_half = 0.131946891450771;
    const double lift = 0.257610597594363;
    check_height(acs_height(4096, 4096, 10, .80, .02, .5), lift);
    check_height(acs_height(4096, 4096, 10, .80, .02, 0), 2 * second_half);
    check_height(acs_height(4096, 4096, 10, .80, .02, 1e10), 2 * first_half);
    assert(acs_height(1, 0, 10, .80, .02, .5) == -1);
    assert(acs_height(-1, 4096, 10, .80, .02, .5) == -1);

    struct AcsHeightConfig c = example;
    check_height(acs_height_at(&c, 10000), 12);
    check_height(acs_height_at(&c, 7952), 12 - first_half);
    check_height(acs_height_at(&c, 12048), 12 + first_half);
    check_height(acs_height_at(&c, 14096), 12 + lift);

    c.reference_count = 14096;
    c.reference_turns = 10.5;
    c.reference_height = 12 + lift;
    check_height(acs_height_at(&c, 16144), c.reference_height + second_half);
    check_height(acs_height_at(&c, 12048), 12 + first_half);
    check_height(acs_height_at(&c, 10000), 12);

    // Two encoder turns per drum turn, decreasing counts on lift.
    c = example;
    c.gear_ratio = 2;
    c.count_sign = -1;
    check_height(acs_height_at(&c, 1808), 12 + lift);
    check_height(acs_height_at(&c, 14096), 12 - first_half);

    c = example;
    c.reference_turns = 10;
    c.reference_count = 0;
    check_height(acs_height_at(&c, -40960), 12 - 20 * first_half);
    check_height(acs_height_at(&c, 40960), 12 + 20 * second_half);
    assert(acs_height_at(&c, -40961) == -1);
    assert(acs_height_at(&c, 40961) == -1);
    c.reference_count = INT32_MIN;
    assert(acs_height_at(&c, INT32_MAX) == -1);

    assert(acs_height_at(NULL, 0) == -1);
    c = example;
    c.count_sign = 0;
    assert(acs_height_at(&c, 10000) == -1);
    c = example;
    c.gear_ratio = 0;
    assert(acs_height_at(&c, 10000) == -1);
    c = example;
    c.reference_turns = c.layer_ends[c.layer_count - 1] + 1;
    assert(acs_height_at(&c, 10000) == -1);
    c = example;
    c.reference_height = NAN;
    assert(acs_height_at(&c, 10000) == -1);
}

void test_calibration(void) {
    struct AcsHeightConfig c = example;
    double pitch[] = {.03, .04};
    c.layer_pitch = pitch;
    const double pi = acos(-1);
    check_height(acs_height_at(&c, 14096), 12 + (hypot(pi * .80, .03) + hypot(pi * .84, .04)) / 20);
    pitch[1] = -1;
    assert(acs_measure_height(&c, 10000, 1, 0).status == ACS_BAD_CONFIG);
    c = example;
    assert(acs_measure_height(&c, 10000, -1, 0).status == ACS_BAD_TIME);
    assert(acs_measure_height(&c, 10000, 0, NAN).status == ACS_BAD_CONFIG);
    c.reference_count = INT64_MAX;
    assert(acs_measure_height(&c, INT64_MIN, 0, 0).status == ACS_OVERFLOW);
    check_height(acs_measure_height(&c, INT64_MAX - 2048, 0, 0).metres, 12 - pi * .04);
    c.gear_ratio = DBL_TRUE_MIN;
    assert(acs_measure_height(&c, INT64_MAX - 1, 0, 0).status == ACS_OVERFLOW);
    c = example;
    c.first_diameter = DBL_MAX / 4;
    assert(acs_measure_height(&c, 10000 + 8192, 0, 0).status == ACS_OVERFLOW);
    c = example;
    c.reference_count = INT64_MAX;
    c.gear_ratio = DBL_MAX;
    c.counts_per_turn = INT32_MAX;
    assert(acs_measure_height(&c, INT64_MAX - 1, 0, 0).status == ACS_OVERFLOW);

    c = example;
    struct AcsKnot table[] = {{-1, 11}, {0, 12}, {2, 15}};
    c.table_count = 3;
    assert(acs_height_at(&c, 10000) == -1);
    c.table = table;
    check_height(acs_height_at(&c, 10000 - 4096), 11);
    check_height(acs_height_at(&c, 10000 - 2048), 11.5);
    check_height(acs_height_at(&c, 10000 + 4096), 13.5);
    check_height(acs_height_at(&c, 10000 + 8192), 15);
    assert(acs_height_at(&c, 10000 + 8193) == -1);
    assert(acs_height_at(&c, 10000 - 4097) == -1);
    table[2].height = NAN;
    assert(acs_height_at(&c, 10000) == -1);
    table[2].height = 12;
    assert(acs_height_at(&c, 10000) == -1);
    table[2] = (struct AcsKnot){0, 15};
    assert(acs_height_at(&c, 10000) == -1);
    table[2].turns = NAN;
    assert(acs_height_at(&c, 10000) == -1);
    c.table_count = 2;
    table[1].height = 12.5;
    assert(acs_height_at(&c, 10000) == -1);
    c.table_count = 1;
    assert(acs_height_at(&c, 10000) == -1);
}
