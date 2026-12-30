#include "internal.h"
#include <limits.h>

enum AcsStatus acs_encoder_bind(struct AcsEncoder *e, struct AcsEncoderConfig config,
                                struct AcsSample reference, int64_t counts) {
    if (!e) return ACS_BAD_CONFIG;
    *e = (struct AcsEncoder){0};
    if (config.modulus < 2 || config.modulus > (UINT64_C(1) << 32) ||
        !non_negative(config.max_rate) || config.max_rate == 0 ||
        !non_negative(config.max_interval) || !non_negative(config.time_error) ||
        config.max_interval <= 2 * config.time_error)
        return ACS_BAD_CONFIG;
    if (!reference.healthy || reference.raw >= config.modulus) return ACS_SENSOR_FAULT;
    if (!non_negative(reference.time)) return ACS_BAD_TIME;
    *e = (struct AcsEncoder){config, reference, counts, true};
    return ACS_OK;
}

enum AcsStatus acs_encoder_update(struct AcsEncoder *e, struct AcsSample sample) {
    if (!e || !e->bound) return ACS_LOST_REFERENCE;
    // Any rejected update requires a new independently verified binding.
    e->bound = false;
    const int64_t modulus = (int64_t)e->config.modulus;
    if (!sample.healthy || sample.raw >= modulus) return ACS_SENSOR_FAULT;
    if (!non_negative(sample.time) || sample.time <= e->last.time) return ACS_BAD_TIME;
    const double dt = sample.time - e->last.time;
    const double longest = dt + 2 * e->config.time_error;
    if (dt <= 2 * e->config.time_error) return ACS_BAD_TIME;
    if (longest > e->config.max_interval) return ACS_STALE;

    // The two nearest congruent increments are forward and forward - modulus.
    // Exactly one must fit the hardware count-rate bound.
    int64_t forward = (int64_t)sample.raw - e->last.raw;
    if (forward < 0) forward += modulus;
    const double limit = ceil(longest * e->config.max_rate);
    if (!non_negative(limit) || limit >= modulus) return ACS_AMBIGUOUS_WRAP;
    const bool up = forward <= limit;
    const bool down = modulus - forward <= limit;
    if (up && down) return ACS_AMBIGUOUS_WRAP;
    if (!up && !down) return ACS_RATE_EXCEEDED;
    const int64_t delta = up ? forward : forward - modulus;
    if ((delta > 0 && e->counts > INT64_MAX - delta) ||
        (delta < 0 && e->counts < INT64_MIN - delta))
        return ACS_OVERFLOW;
    e->counts += delta;
    e->last = sample;
    e->bound = true;
    return ACS_OK;
}
