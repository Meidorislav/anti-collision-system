#include "internal.h"

// Instantaneous speed uncertainty at the end of a two-sample window.
// Both the runtime estimate and the design check use this same expression.
double acs_speed_error(struct AcsMotionConfig c, double height_error_sum, double speed, double dt) {
    const double dt_error = 2 * c.time_error;
    return (height_error_sum + fabs(speed) * dt_error) / (dt - dt_error) +
           0.5 * c.acceleration_bound * (dt + dt_error) + c.extra_speed_error;
}

enum AcsStatus acs_motion(struct AcsMotionConfig c, struct AcsHeight prev, struct AcsHeight cur,
                          double now, bool stop_confirmed, struct AcsMotion *out) {
    if (!out || !non_negative(c.max_age) || !non_negative(c.time_error) ||
        !non_negative(c.acceleration_bound) || !non_negative(c.extra_speed_error))
        return ACS_BAD_CONFIG;
    if (prev.status != ACS_OK || cur.status != ACS_OK || !non_negative(prev.metres) ||
        !non_negative(cur.metres) || !non_negative(prev.error) || !non_negative(cur.error))
        return ACS_SENSOR_FAULT;
    if (!non_negative(now) || !non_negative(prev.time) || !non_negative(cur.time) ||
        now < cur.time || cur.time <= prev.time)
        return ACS_BAD_TIME;
    const double age = now - cur.time + c.time_error;
    if (age > c.max_age) return ACS_STALE;
    const double dt = cur.time - prev.time;
    const double dt_error = 2 * c.time_error;
    if (dt <= dt_error) return ACS_BAD_TIME;
    const double speed = (cur.metres - prev.metres) / dt;
    const double error = acs_speed_error(c, prev.error + cur.error, speed, dt);
    if (!non_negative(fabs(speed) + error)) return ACS_OVERFLOW;
    enum AcsDirection direction = ACS_UNCERTAIN;
    if (speed > error) direction = ACS_ASCENDING;
    if (speed < -error) direction = ACS_DESCENDING;
    if (stop_confirmed) {
        if (direction != ACS_UNCERTAIN) return ACS_INCONSISTENT_STOP;
        direction = ACS_STOPPED;
    }
    *out = (struct AcsMotion){.time = cur.time,
                              .interval = dt,
                              .age = age,
                              .speed = speed,
                              .error = error,
                              .direction = direction};
    return ACS_OK;
}
