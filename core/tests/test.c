#include "acs.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#ifdef NDEBUG
#error "Tests require assertions"
#endif

#define CHECK(h, dir, d) acs_check(h, dir, d, 0, 1, 2, 15, 19, 25, 36)

void test_calibration(void);
void test_motion(void);
void test_limits(void);
void test_encoder(void);
void test_collision(void);
void test_invalid_inputs(void);
void test_diagnostics(void);
void test_extreme_ranges(void);
void test_height(void);

int main(void) {
    test_calibration();
    test_motion();
    test_limits();
    test_encoder();
    test_height();
    test_extreme_ranges();
    test_diagnostics();
    test_invalid_inputs();
    test_collision();
    assert(acs_distance(3, .5, 2, 4, .25) == 4);
    assert(acs_distance(2, .25, 0, 2, 0) == 1.5);
    assert(acs_distance(1, 1, 1, 0, 1) == -1);
    assert(acs_distance(NAN, 1, 1, 2, 1) == -1);
    assert(acs_valid(2, 15, 19, 25, 36, 1));
    assert(!acs_valid(2, 15, 15, 25, 36, 1));
    assert(!acs_valid(2, 15, NAN, 25, 36, 1));
    assert(CHECK(10, 1, 4.99) == ACS_CLEAR);
    assert(CHECK(10, 1, 5) == ACS_UPPER);
    assert(CHECK(30, -1, 5) == ACS_LOWER);
    assert(CHECK(5, -1, 3) == ACS_LOWER);
    assert(CHECK(35, 1, 1) == ACS_UPPER);
    for (int h = 15; h <= 25; h++)
        assert(CHECK(h, 0, 0) == ACS_OUTSIDE);
    assert(CHECK(2, 0, 0) == ACS_OUTSIDE && CHECK(36, 0, 0) == ACS_OUTSIDE);
    assert(CHECK(10, 0, -1) == ACS_INVALID);
    assert(acs_check(14.75, 0, 0, .25, 1, 2, 15, 19, 25, 36) == ACS_OUTSIDE);
    assert(acs_check(24, 0, 0, .05, 2, 2, 15, 19, 22, 36) == ACS_PLATFORM);
    assert(acs_check(24, 0, 0, .05, 1, 2, 15, 19, 22, 36) == ACS_CLEAR);
    puts("C: encoder, height, motion, braking, zones, geometry, collision, compatibility OK");
}
