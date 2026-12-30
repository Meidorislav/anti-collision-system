#ifndef ACS_INTERNAL_H
#define ACS_INTERNAL_H

#include "acs.h"
#include <float.h>
#include <math.h>

#if defined(__FAST_MATH__) || __FINITE_MATH_ONLY__ > 0
#error "ACS requires finite checks and IEEE floating point behaviour"
#endif

static inline int non_negative(double x) {
    return x >= 0 && x <= DBL_MAX;
}
static inline double larger(double x, double y) {
    return x > y ? x : y;
}

// Account for cancellation in differences of coordinates at a threshold.
// This numerical guard is independent of the physical error bounds.
static const double guard_factor = 32 * DBL_EPSILON;
static inline double acs_guard(double scale) {
    return guard_factor * larger(1, scale);
}

static inline bool reached(double available, double required, double scale) {
    return available - required <= acs_guard(scale);
}

double acs_speed_error(struct AcsMotionConfig c, double height_error_sum, double speed, double dt);
bool acs_geometry_valid(const struct AcsGeometry *);
bool acs_height_covers(const struct AcsHeightConfig *, double low, double high);
#endif
