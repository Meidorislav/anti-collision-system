#include "internal.h"

// Compatibility entry point for the original simulator, with its fixed scene.
// The full assessment uses the configured geometry and both directions.
int acs_check(double height, int direction, double distance, double error, double reach, double h0,
              double h1, double h2, double h3, double h4) {
    const struct AcsZones z = {.h = {h0, h1, h2, h3, h4}, .minimum = {1, 1, 1, 1}};
    struct AcsMargins margins;
    if (acs_margins(&z, height, error, &margins) != ACS_OK || !non_negative(distance) ||
        !non_negative(reach) || direction < -1 || direction > 1)
        return ACS_INVALID;
    if (margins.area == ACS_OUT_OF_BOUNDS || margins.area == ACS_FORBIDDEN) return ACS_OUTSIDE;
    if (direction < 0 && reached(margins.down, distance, height)) return ACS_LOWER;
    if (direction > 0 && reached(margins.up, distance, h4)) return ACS_UPPER;

    const double low = height - error - (direction < 0 ? distance : 0);
    const double high = height + error + (direction > 0 ? distance : 0);
    const double gap = 0.3;
    if (reached(2 - reach, gap, 2) && reached(low - 3.6 - 20.5, gap, 24.1) &&
        reached(18.5 - (high - 0.7), gap, 19.2))
        return ACS_PLATFORM;
    return ACS_CLEAR;
}
