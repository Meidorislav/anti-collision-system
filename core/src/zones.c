#include "internal.h"

bool acs_zones_valid(const struct AcsZones *z) {
    if (!z) return false;
    for (size_t i = 0; i < 5; ++i) {
        if (!non_negative(z->h[i]) || !non_negative(z->error[i]) ||
            !non_negative(z->h[i] + z->error[i]))
            return false;
        if (i == 0) continue;
        const double separation = (z->h[i] - z->error[i]) - (z->h[i - 1] + z->error[i - 1]);
        if (!non_negative(z->minimum[i - 1]) || separation <= 0 || separation < z->minimum[i - 1])
            return false;
    }
    return true;
}

enum AcsStatus acs_margins(const struct AcsZones *z, double height, double error,
                           struct AcsMargins *out) {
    if (!out || !acs_zones_valid(z) || !non_negative(height) || !non_negative(error))
        return ACS_BAD_CONFIG;
    const double low = height - error, high = height + error;
    if (!non_negative(high)) return ACS_OVERFLOW;
    *out = (struct AcsMargins){.area = ACS_FORBIDDEN};
    if (reached(low, z->h[0] + z->error[0], height) ||
        reached(z->h[4] - z->error[4], high, z->h[4])) {
        out->area = ACS_OUT_OF_BOUNDS;
        return ACS_OK;
    }
    // Point 2 is not a travel boundary and never authorizes transit.
    for (size_t i = 0; i <= 3; i += 3) {
        const double down = low - (z->h[i] + z->error[i]);
        const double up = (z->h[i + 1] - z->error[i + 1]) - high;
        if (down > acs_guard(height) && up > acs_guard(z->h[i + 1])) {
            *out = (struct AcsMargins){i == 0 ? ACS_BOTTOM : ACS_TOP, down, up};
            break;
        }
    }
    return ACS_OK;
}

int acs_valid(double h0, double h1, double h2, double h3, double h4, double minimum_interval) {
    const struct AcsZones z = {
        .h = {h0, h1, h2, h3, h4},
        .minimum = {minimum_interval, minimum_interval, minimum_interval, minimum_interval}};
    return minimum_interval > 0 && acs_zones_valid(&z);
}
