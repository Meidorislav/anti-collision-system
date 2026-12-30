#include "internal.h"

enum AcsStatus acs_stop(struct AcsBrake b, double speed, double latency, struct AcsStop *out) {
    if (!out || !non_negative(speed) || !non_negative(latency) || !non_negative(b.brake_delay) ||
        !non_negative(b.acceleration) || !non_negative(b.reserve))
        return ACS_BAD_CONFIG;
    if (!non_negative(b.deceleration) || b.deceleration == 0) return ACS_NO_BRAKING;

    const double delay = latency + b.brake_delay;
    const double peak = speed + b.acceleration * delay;
    const double reaction = (speed + 0.5 * b.acceleration * delay) * delay;
    const double braking = 0.5 * peak * peak / b.deceleration;
    const double distance = reaction + braking + b.reserve;
    const double time = delay + peak / b.deceleration;
    if (!non_negative(distance) || !non_negative(time)) return ACS_OVERFLOW;
    *out = (struct AcsStop){speed, delay, peak, reaction, braking, distance, time};
    return ACS_OK;
}

double acs_distance(double speed, double latency, double acceleration, double deceleration,
                    double reserve) {
    const struct AcsBrake b = {0, acceleration, deceleration, reserve};
    struct AcsStop stop;
    return acs_stop(b, speed, latency, &stop) == ACS_OK ? stop.distance : -1;
}
