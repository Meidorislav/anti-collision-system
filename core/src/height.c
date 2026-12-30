#include "acs.h"
#include "internal.h"
#include <limits.h>

// Turns already wound on the layer spanning [start, end].
static double filled_turns(double position, double start, double end) {
    if (position <= start) return 0;
    if (position >= end) return end - start;
    return position - start;
}

// A measured characteristic already includes winding and reeving.
// Validate all knots before accepting a result, including unused intervals.
static enum AcsStatus interpolate(const struct AcsHeightConfig *c, double turns, double *metres) {
    if (!c->table || c->table_count < 2) return ACS_BAD_CONFIG;
    bool anchored = false;
    size_t upper = 0;
    for (size_t i = 0; i < c->table_count; ++i) {
        const struct AcsKnot k = c->table[i];
        if (!isfinite(k.turns) || !non_negative(k.height)) return ACS_BAD_CONFIG;
        if (i && (k.turns <= c->table[i - 1].turns || k.height <= c->table[i - 1].height))
            return ACS_BAD_CONFIG;
        if (k.turns == 0 && k.height == c->reference_height) anchored = true;
        if (k.turns < turns) upper = i + 1;
    }
    if (!anchored) return ACS_BAD_CONFIG;
    if (turns < c->table[0].turns || upper == c->table_count) return ACS_OUT_OF_RANGE;
    const struct AcsKnot end = c->table[upper];
    if (turns == end.turns) {
        *metres = end.height;
    } else {
        const struct AcsKnot start = c->table[upper - 1];
        const double fraction = (turns - start.turns) / (end.turns - start.turns);
        *metres = start.height + fraction * (end.height - start.height);
    }
    return ACS_OK;
}

static double turn_length(const struct AcsHeightConfig *c, size_t i) {
    const double diameter = c->first_diameter + 2.0 * i * c->rope_diameter;
    const double pitch = c->layer_pitch ? c->layer_pitch[i] : 0;
    const double circumference = 3.141592653589793 * diameter;
    return pitch == 0 ? circumference : hypot(circumference, pitch);
}

// Called only after validating every layer or knot at the reference.
bool acs_height_covers(const struct AcsHeightConfig *c, double low, double high) {
    double bottom = c->reference_height, top = bottom;
    if (c->table) {
        bottom = c->table[0].height;
        top = c->table[c->table_count - 1].height;
    } else {
        double start = 0;
        for (size_t i = 0; i < c->layer_count; ++i) {
            const double end = c->layer_ends[i];
            const double filled = filled_turns(c->reference_turns, start, end);
            const double step = turn_length(c, i) / c->lines;
            bottom -= step * filled;
            top += step * (end - start - filled);
            start = end;
        }
    }
    return isfinite(bottom) && isfinite(top) && bottom <= low && high <= top;
}

static enum AcsStatus calculate(const struct AcsHeightConfig *c, int64_t counts, double *metres) {
    if (!c || c->counts_per_turn <= 0 || (c->count_sign != 1 && c->count_sign != -1) ||
        !non_negative(c->gear_ratio) || c->gear_ratio == 0 || !non_negative(c->reference_height))
        return ACS_BAD_CONFIG;

    // Subtract in integer space before converting to double. A larger
    // difference cannot represent every count in binary64.
    const uint64_t magnitude = counts >= c->reference_count
                                   ? (uint64_t)counts - (uint64_t)c->reference_count
                                   : (uint64_t)c->reference_count - (uint64_t)counts;
    if (magnitude > (UINT64_C(1) << 53)) return ACS_OVERFLOW;
    const double delta = counts >= c->reference_count ? (double)magnitude : -(double)magnitude;
    const double turns = c->count_sign * delta / c->counts_per_turn / c->gear_ratio;
    if (!isfinite(turns)) return ACS_OVERFLOW;
    if (c->table || c->table_count) return interpolate(c, turns, metres);

    if (!c->layer_ends || c->layer_count == 0 || c->lines <= 0 ||
        !non_negative(c->first_diameter) || c->first_diameter == 0 ||
        !non_negative(c->rope_diameter) || !non_negative(c->reference_turns))
        return ACS_BAD_CONFIG;
    const double reference = c->reference_turns;
    const double limit = c->layer_ends[c->layer_count - 1];
    if (!non_negative(limit) || reference > limit) return ACS_BAD_CONFIG;

    // Compare travel before adding it to the reference: a large reference
    // can otherwise swallow an entire encoder count.
    const int unwinding = turns < 0;
    const double travel = unwinding ? -turns : turns;
    const double available = unwinding ? reference : limit - reference;
    double current = reference + turns;
    if (travel > available) {
        // Allow only roundoff from the input values and arithmetic. Never
        // absorb half a count or more, even for a very large winding limit.
        const double scale = unwinding ? reference : limit;
        const double roundoff = 4 * DBL_EPSILON * scale;
        const double half_count = 0.5 / c->counts_per_turn / c->gear_ratio;
        const double excess = travel - available;
        if (excess > roundoff || excess >= half_count) return ACS_OUT_OF_RANGE;
        current = unwinding ? 0 : limit;
    }
    if (delta != 0 && current == reference) return ACS_OVERFLOW;

    double rope_change = 0;
    double start = 0;
    for (size_t i = 0; i < c->layer_count; ++i) {
        const double end = c->layer_ends[i];
        if (!non_negative(end) || end <= start) return ACS_BAD_CONFIG;

        if (c->layer_pitch && !non_negative(c->layer_pitch[i])) return ACS_BAD_CONFIG;
        const double per_turn = turn_length(c, i);
        if (!non_negative(per_turn)) return ACS_OVERFLOW;

        // Unwinding gives a negative difference, even across several layers.
        const double before = filled_turns(reference, start, end);
        const double after = filled_turns(current, start, end);
        rope_change += per_turn * (after - before);
        start = end;
    }

    *metres = c->reference_height + rope_change / c->lines;
    if (!isfinite(*metres)) return ACS_OVERFLOW;
    return *metres < 0 ? ACS_OUT_OF_RANGE : ACS_OK;
}

struct AcsHeight acs_measure_height(const struct AcsHeightConfig *c, int64_t counts, double time,
                                    double error) {
    struct AcsHeight h = {.time = time, .error = error};
    if (!non_negative(time))
        h.status = ACS_BAD_TIME;
    else if (!non_negative(error))
        h.status = ACS_BAD_CONFIG;
    else
        h.status = calculate(c, counts, &h.metres);
    if (h.status != ACS_OK) h.metres = -1;
    return h;
}

double acs_height_at(const struct AcsHeightConfig *c, int32_t counts) {
    return acs_measure_height(c, counts, 0, 0).metres;
}

double acs_height(int counts, int counts_per_turn, int lines, double first_diameter,
                  double rope_diameter, double turns_first_layer) {
    if (!non_negative(turns_first_layer) || !non_negative(first_diameter) || first_diameter == 0)
        return -1;

    // The simulator supplies only one transition. Keep only reachable layers.
    const int two_layers = turns_first_layer > 0 && turns_first_layer < INT_MAX;
    const double ends[] = {turns_first_layer, INT_MAX};
    const struct AcsHeightConfig config = {
        .counts_per_turn = counts_per_turn,
        .gear_ratio = 1,
        .count_sign = 1,
        .lines = lines,
        .first_diameter =
            turns_first_layer == 0 ? first_diameter + 2 * rope_diameter : first_diameter,
        .rope_diameter = rope_diameter,
        .layer_ends = two_layers ? ends : &ends[1],
        .layer_count = two_layers ? 2 : 1,
    };
    return acs_height_at(&config, counts);
}
