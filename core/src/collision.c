#include "internal.h"

static enum AcsStatus design_stop(const struct AcsConfig *c, struct AcsBrake brake, double speed,
                                  double latency, struct AcsStop *out) {
    if (!non_negative(speed)) return ACS_BAD_CONFIG;
    // The error is convex in dt: constant/(dt-2e) + linear term.
    // Its maximum on the permitted interval occurs at one of the endpoints.
    const double longest = c->encoder.max_interval - 2 * c->motion.time_error;
    const double shortest = c->min_sample_interval;
    const double sum = 2 * c->height_error;
    double error = acs_speed_error(c->motion, sum, speed, longest);
    // A zero minimum is allowed only when the numerator is identically zero.
    if (shortest > 0) error = larger(error, acs_speed_error(c->motion, sum, speed, shortest));
    if (!non_negative(speed + error)) return ACS_OVERFLOW;
    return acs_stop(brake, speed + error, latency, out);
}

static enum AcsStatus workspace(const struct AcsConfig *c) {
    const struct AcsZones *z = &c->zones;
    if (!acs_height_covers(&c->height, z->h[0] - z->error[0], z->h[4] + z->error[4]))
        return ACS_OUT_OF_RANGE;
    const double dt_error = 2 * c->motion.time_error;
    if (!non_negative(c->min_sample_interval) ||
        c->min_sample_interval > c->encoder.max_interval - dt_error ||
        ((c->height_error > 0 || dt_error > 0) && c->min_sample_interval <= dt_error))
        return ACS_BAD_CONFIG;
    const double latency = c->motion.max_age + c->cycle_delay + c->output_delay;
    struct AcsStop down, up;
    enum AcsStatus status = design_stop(c, c->down, c->design_down, latency, &down);
    if (status != ACS_OK) return status;
    status = design_stop(c, c->up, c->design_up, latency, &up);
    if (status != ACS_OK) return status;
    const double required =
        down.distance + up.distance + 2 * (c->height_error + c->geometry.rollback);
    if (!isfinite(required)) return ACS_OVERFLOW;
    for (size_t i = 0; i <= 3; i += 3) {
        const double width = (z->h[i + 1] - z->error[i + 1]) - (z->h[i] + z->error[i]);
        if (reached(width, required, z->h[i + 1])) return ACS_NO_WORKSPACE;
    }
    return ACS_OK;
}

enum AcsStatus acs_init(struct AcsCore *s, const struct AcsConfig *c, struct AcsSample ref) {
    if (!s) return ACS_BAD_CONFIG;
    *s = (struct AcsCore){.blocked = true};
    if (!c || !c->bounds_confirmed || !acs_zones_valid(&c->zones) ||
        !non_negative(c->cycle_delay) || c->cycle_delay == 0 || !non_negative(c->output_delay) ||
        !non_negative(c->motion.max_age) || !non_negative(c->motion.acceleration_bound) ||
        !non_negative(c->motion.extra_speed_error) ||
        c->motion.time_error != c->encoder.time_error || c->motion.max_age < c->motion.time_error)
        return ACS_BAD_CONFIG;
    if (!acs_geometry_valid(&c->geometry) || c->geometry.max_age < c->motion.time_error)
        return ACS_BAD_GEOMETRY;
    // The absolute limit must allow at least the guaranteed braking rates.
    const double limit = c->geometry.max_vertical_acceleration;
    if (limit > 0 && (limit < c->up.deceleration || limit < c->down.deceleration))
        return ACS_BAD_CONFIG;
    enum AcsStatus status =
        acs_encoder_bind(&s->encoder, c->encoder, ref, c->height.reference_count);
    if (status != ACS_OK) return status;
    s->current = acs_measure_height(&c->height, s->encoder.counts, ref.time, c->height_error);
    if (s->current.status != ACS_OK) return s->current.status;
    status = workspace(c);
    if (status != ACS_OK) return status;
    s->config = c;
    s->last_check = s->last_inhibit = ref.time;
    return ACS_OK;
}

static enum AcsStatus observe(struct AcsCore *s, const struct AcsSample *sample, double now,
                              struct AcsAssessment *a) {
    const struct AcsConfig *c = s->config;
    if (!non_negative(now) || now < s->last_check || (sample && sample->time > now)) {
        s->encoder.bound = false;
        return ACS_BAD_TIME;
    }
    // Check the task clock BEFORE accepting a new sample. A fresh reading
    // cannot reconstruct a protection cycle that did not run.
    a->cycle_overrun = now > s->last_check + c->cycle_delay;
    s->last_check = now;
    if (!s->encoder.bound) return ACS_LOST_REFERENCE;
    if (sample) {
        enum AcsStatus status = acs_encoder_update(&s->encoder, *sample);
        if (status != ACS_OK) return status;
        if (sample->time - s->current.time < c->min_sample_interval) {
            s->encoder.bound = false;
            return ACS_BAD_TIME;
        }
        const struct AcsHeight h =
            acs_measure_height(&c->height, s->encoder.counts, sample->time, c->height_error);
        if (h.status != ACS_OK) {
            s->encoder.bound = false;
            return h.status;
        }
        if (s->have_pair) {
            s->last_interval = s->current.time - s->previous.time;
            s->last_speed = (s->current.metres - s->previous.metres) / s->last_interval;
        }
        s->previous = s->current;
        s->current = h;
        s->have_pair = true;
    }
    const double age = now - s->current.time + c->motion.time_error;
    if (age > c->encoder.max_interval) {
        s->encoder.bound = false;
        return ACS_STALE;
    }
    if (age > c->motion.max_age) return ACS_STALE;
    if (!s->have_pair) return ACS_NEED_SAMPLE;
    a->height = s->current;
    struct AcsMotion *m = &a->motion;
    enum AcsStatus status =
        acs_motion(c->motion, s->previous, s->current, now, s->encoder.last.stop_confirmed, m);
    if (status != ACS_OK) return status;
    if (s->last_interval > 0) {
        // Difference of average velocities at the two interval midpoints.
        const double dt = s->last_interval + 0.5 * (m->interval - s->last_interval);
        m->acceleration = (m->speed - s->last_speed) / dt;
        if (!isfinite(m->acceleration)) return ACS_OVERFLOW;
        m->has_acceleration = true;
    }
    return ACS_OK;
}

// Intersect the complete braking envelope with a signed displacement bound.
// The lower parabola is concave, the upper one convex: both outer extrema
// over [t0,t1] are at endpoints. Include the reserves even before braking.
static enum AcsStatus window_heights(const struct AcsConfig *c, const struct AcsAssessment *a,
                                     double t0, double t1, struct AcsRange *h) {
    const double accel = c->geometry.max_vertical_acceleration;
    const double v = a->motion.speed, e = a->motion.error;
    const double z = a->height.metres, pad = a->height.error + c->geometry.rollback;
    const double r0 = e * t0 + .5 * accel * t0 * t0;
    const double r1 = e * t1 + .5 * accel * t1 * t1;
    const double d0 = v * t0, d1 = v * t1;
    const double scale = fabs(z) + fabs(d1) + r1 + pad + larger(c->up.reserve, c->down.reserve);
    const double guard = acs_guard(scale);
    // This sum bounds the magnitude of both endpoints, before clipping.
    if (!isfinite(scale + guard)) return ACS_OVERFLOW;
    const double low = z - larger(r0 - d0, r1 - d1) - pad - c->down.reserve - guard;
    const double high = z + larger(r0 + d0, r1 + d1) + pad + c->up.reserve + guard;
    h->lo = larger(h->lo, low);
    if (high < h->hi) h->hi = high;
    // acs_clearance validates the intersected interval before inspecting it.
    return ACS_OK;
}

static enum AcsStatus sweep(const struct AcsConfig *c, const struct AcsPose *p,
                            struct AcsRange heights, struct AcsAssessment *a) {
    const struct AcsGeometry *g = &c->geometry;
    const double skew = fabs(p->time - a->motion.time) + 2 * c->motion.time_error;
    const double end = larger(a->down.time, a->up.time) + g->extra_time;
    a->horizon = end + skew;
    if (!isfinite(heights.lo) || !isfinite(heights.hi) || !isfinite(a->horizon))
        return ACS_OVERFLOW;

    // Even with a separate interlock allow a full cycle, output latency,
    // sample age, clock skew and settling. Never shorten the vertical path.
    a->pose_horizon = a->horizon;
    if (p->held_on_block)
        a->pose_horizon = a->motion.age + c->cycle_delay + c->output_delay + g->extra_time + skew;

    const int windows = g->max_vertical_acceleration > 0 ? 4 : 1;
    double t0 = 0;
    for (int i = 1; i <= windows; ++i) {
        const double t1 = end * ((double)i / windows);
        struct AcsRange h = heights;
        if (windows > 1) {
            enum AcsStatus status = window_heights(c, a, t0, t1, &h);
            if (status != ACS_OK) return status;
        }
        // All poses reachable by the end of the window, including those
        // reached earlier and held while the hoist continues moving.
        const double span = t1 + skew;
        struct AcsGap gap;
        enum AcsStatus status =
            acs_clearance(g, p, h, span < a->pose_horizon ? span : a->pose_horizon, &gap);
        if (status != ACS_OK) return status;
        if (i == 1 || gap.metres < a->gap.metres) a->gap = gap;
        t0 = t1;
    }
    return ACS_OK;
}

static enum AcsStatus assess(struct AcsCore *s, const struct AcsPose *p, struct AcsAssessment *a) {
    const struct AcsConfig *c = s->config;
    const struct AcsGeometry *g = &c->geometry;
    if (!p || !p->healthy) return ACS_SENSOR_FAULT;
    if (!non_negative(p->time) || p->time > a->time || p->time < s->last_pose) return ACS_BAD_TIME;
    a->pose_time = s->last_pose = p->time;
    if (a->time - p->time + c->motion.time_error > g->max_age) return ACS_STALE;

    const struct AcsMotion m = a->motion;
    const double latency = m.age + c->cycle_delay + c->output_delay;
    enum AcsStatus status = acs_stop(c->down, larger(0, m.error - m.speed), latency, &a->down);
    if (status != ACS_OK) return status;
    status = acs_stop(c->up, larger(0, m.error + m.speed), latency, &a->up);
    if (status != ACS_OK) return status;
    const double h = a->height.metres, error = a->height.error;
    status = acs_margins(&c->zones, h, error, &a->margins);
    if (status != ACS_OK) return status;
    // A single jump across the forbidden band must not look like a
    // legitimate arrival in the opposite workspace.
    if ((a->margins.area == ACS_TOP && s->previous.metres <= c->zones.h[1]) ||
        (a->margins.area == ACS_BOTTOM && s->previous.metres >= c->zones.h[3]))
        a->hazards |= ACS_BAD_AREA;
    const double down = a->down.distance + g->rollback, up = a->up.distance + g->rollback;
    if (a->margins.area == ACS_BOTTOM || a->margins.area == ACS_TOP) {
        if (reached(a->margins.down, down, h)) a->hazards |= ACS_DOWN_LIMIT;
        if (reached(a->margins.up, up, c->zones.h[4])) a->hazards |= ACS_UP_LIMIT;
    } else {
        a->hazards |= ACS_BAD_AREA;
    }

    const struct AcsRange heights = {h - error - down, h + error + up};
    status = sweep(c, p, heights, a);
    if (status != ACS_OK) return status;
    if (a->gap.metres <= g->clearance) a->hazards |= ACS_NEAR_PLATFORM;
    return ACS_OK;
}

static void inhibit(struct AcsCore *s, enum AcsStatus status, unsigned hazards) {
    s->blocked = true;
    s->last_inhibit = s->last_check;
    if (hazards && !s->trip.hazards) {
        s->trip.hazards = hazards;
        s->trip.hazard_time = s->last_check;
    }
    // Waiting for the second reading is normal during initialisation.
    if (status != ACS_OK && status != ACS_NEED_SAMPLE && s->trip.fault == ACS_OK) {
        s->trip.fault = status;
        s->trip.fault_time = s->last_check;
    }
}

enum AcsStatus acs_rebind(struct AcsCore *s, const struct AcsConfig *c, struct AcsSample ref) {
    if (!s || !s->config) return ACS_BAD_CONFIG;
    struct AcsCore next;
    enum AcsStatus status = acs_init(&next, c, ref);
    if (status == ACS_OK && ref.time < s->last_check) status = ACS_BAD_TIME;
    if (status != ACS_OK) {
        s->encoder.bound = false;
        inhibit(s, status, 0);
        return status;
    }
    next.trip = s->trip;
    *s = next;
    return ACS_OK;
}

struct AcsAssessment acs_step(struct AcsCore *s, const struct AcsSample *sample,
                              const struct AcsPose *p, double now) {
    struct AcsAssessment a = {
        .time = now, .status = ACS_BAD_CONFIG, .blocked = true, .decision = ACS_UNAVAILABLE};
    if (s && s->config) {
        a.status = observe(s, sample, now, &a);
        if (a.status == ACS_OK) a.status = assess(s, p, &a);
        if (a.cycle_overrun && (a.status == ACS_OK || a.status == ACS_NEED_SAMPLE))
            a.status = ACS_CYCLE_OVERRUN;
        if (a.status == ACS_OK) a.decision = a.hazards ? ACS_THREAT : ACS_NO_THREAT;
        if (a.decision != ACS_NO_THREAT) inhibit(s, a.status, a.hazards);
        a.trip = s->trip;
        a.blocked = s->blocked;
    }
    if (a.status != ACS_OK) a.height = (struct AcsHeight){.status = a.status, .metres = -1};
    return a;
}

enum AcsStatus acs_reset(struct AcsCore *s, const struct AcsPose *p, double now,
                         bool self_test_passed) {
    const struct AcsAssessment a = acs_step(s, NULL, p, now);
    if (a.status != ACS_OK) return a.status;
    if (a.decision != ACS_NO_THREAT) return ACS_RESET_DENIED;
    if (a.motion.direction != ACS_STOPPED || a.motion.time <= s->last_inhibit)
        return ACS_STOP_REQUIRED;
    if (!self_test_passed) {
        inhibit(s, ACS_SELF_TEST_FAILED, 0);
        return ACS_SELF_TEST_FAILED;
    }
    s->trip = (struct AcsTrip){0};
    s->blocked = false;
    return ACS_OK;
}
