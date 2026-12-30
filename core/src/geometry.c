#include "internal.h"

// Enclose continuous motion by boxes. Slicing along the link tightens the
// bound without sampling time or angles. Fewer slices only cost clearance.
enum { SLICES = 16 };
static const double pi = 3.141592653589793;

static bool vector_ok(struct AcsVec v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static bool box_ok(struct AcsBox b) {
    return vector_ok(b.lo) && vector_ok(b.hi) && b.lo.x < b.hi.x && b.lo.y < b.hi.y &&
           b.lo.z < b.hi.z;
}

static bool interval_ok(struct AcsRange r) {
    return isfinite(r.lo) && isfinite(r.hi) && r.lo <= r.hi;
}

bool acs_geometry_valid(const struct AcsGeometry *g) {
    if (!g || !box_ok(g->drive) || !g->platform || !g->platform_count ||
        !vector_ok(g->elevator_half) || g->elevator_half.x <= 0 || g->elevator_half.y <= 0 ||
        g->elevator_half.z <= 0 || !non_negative(g->clearance) ||
        !non_negative(g->extension_speed) || !non_negative(g->lateral_sway) ||
        !non_negative(g->extra_time) || !non_negative(g->rollback) || !non_negative(g->max_age) ||
        !non_negative(g->max_vertical_acceleration))
        return false;
    for (size_t i = 0; i < g->platform_count; ++i)
        if (!box_ok(g->platform[i])) return false;
    for (int i = 0; i < 2; ++i) {
        const struct AcsLink l = g->links[i];
        if (!vector_ok(l.pivot) || !non_negative(l.length) || l.length == 0 ||
            !non_negative(l.radius) || l.radius == 0 || !non_negative(l.max_angular_speed))
            return false;
    }
    return true;
}

static double axis_gap(double a, double b, double c, double d) {
    return larger(0, larger(c - b, a - d));
}

static bool inspect(const struct AcsGeometry *g, struct AcsBox b, enum AcsPart part,
                    struct AcsGap *gap) {
    if (!box_ok(b)) return false;
    for (size_t i = 0; i < g->platform_count; ++i) {
        const struct AcsBox p = g->platform[i];
        const double x = axis_gap(b.lo.x, b.hi.x, p.lo.x, p.hi.x);
        const double y = axis_gap(b.lo.y, b.hi.y, p.lo.y, p.hi.y);
        const double z = axis_gap(b.lo.z, b.hi.z, p.lo.z, p.hi.z);
        const double d = hypot(hypot(x, y), z);
        if (!isfinite(d)) return false;
        if (d < gap->metres) *gap = (struct AcsGap){d, part, i};
    }
    return true;
}

static inline double smaller(double x, double y) {
    return x < y ? x : y;
}

static struct AcsRange span(double a, double b) {
    return (struct AcsRange){smaller(a, b), larger(a, b)};
}

// All extrema of sin(theta) and -cos(theta) on a closed interval.
// If the sweep crosses the angle convention's cut, include a full circle.
static void directions(double a, double b, struct AcsRange *x, struct AcsRange *z) {
    if (a <= -pi || b >= pi) {
        *x = *z = (struct AcsRange){-1, 1};
        return;
    }
    *x = span(sin(a), sin(b));
    *z = span(-cos(a), -cos(b));
    if (a <= -pi / 2 && b >= -pi / 2) x->lo = -1;
    if (a <= pi / 2 && b >= pi / 2) x->hi = 1;
    if (a <= 0 && b >= 0) z->lo = -1;
}

// Project every point between distances a and b from the upper hinge.
static struct AcsRange project(struct AcsRange dir, double a, double b) {
    return (struct AcsRange){dir.lo * (dir.lo < 0 ? b : a), dir.hi * (dir.hi > 0 ? b : a)};
}

static double scale_of(struct AcsVec v) {
    return larger(fabs(v.x), larger(fabs(v.y), fabs(v.z)));
}

enum AcsStatus acs_clearance(const struct AcsGeometry *g, const struct AcsPose *p,
                             struct AcsRange h, double horizon, struct AcsGap *out) {
    if (!out || !acs_geometry_valid(g) || !interval_ok(h) || !non_negative(horizon))
        return ACS_BAD_GEOMETRY;
    if (!p || !p->healthy || !non_negative(p->time) || !interval_ok(p->extension))
        return ACS_SENSOR_FAULT;
    const double travel = g->extension_speed * horizon;
    const double left = p->extension.lo - travel, right = p->extension.hi + travel;
    const double sway = g->lateral_sway;
    const struct AcsBox d = g->drive;
    const struct AcsBox drive = {{left + d.lo.x, d.lo.y - sway, h.lo + d.lo.z},
                                 {right + d.hi.x, d.hi.y + sway, h.hi + d.hi.z}};
    struct AcsGap gap = {.metres = INFINITY};
    if (!inspect(g, drive, ACS_DRIVE, &gap)) return ACS_OVERFLOW;
    double scale = larger(scale_of(d.lo), scale_of(d.hi));
    scale = larger(scale, larger(fabs(left), fabs(right)));
    scale = larger(scale, larger(fabs(h.lo), fabs(h.hi)));
    scale = larger(scale, larger(sway, scale_of(g->elevator_half)));
    struct AcsBox tips = {0};
    for (int i = 0; i < 2; ++i) {
        const struct AcsLink l = g->links[i];
        const struct AcsVec v = l.pivot;
        const double r = l.radius;
        const struct AcsRange angle = p->angle[i];
        if (!interval_ok(angle) || angle.lo < -pi || angle.hi > pi) return ACS_SENSOR_FAULT;
        const double sweep = l.max_angular_speed * horizon;
        if (!isfinite(sweep)) return ACS_OVERFLOW;
        struct AcsRange x, z;
        directions(angle.lo - sweep, angle.hi + sweep, &x, &z);
        scale = larger(scale, larger(scale_of(v), larger(l.length, r)));
        for (int j = 0; j < SLICES; ++j) {
            const double a = l.length * ((double)j / SLICES);
            const double b = l.length * ((double)(j + 1) / SLICES);
            const struct AcsRange dx = project(x, a, b), dz = project(z, a, b);
            const struct AcsBox slice = {
                {left + v.x + dx.lo - r, v.y - sway - r, h.lo + v.z + dz.lo - r},
                {right + v.x + dx.hi + r, v.y + sway + r, h.hi + v.z + dz.hi + r}};
            if (!inspect(g, slice, i == 0 ? ACS_LINK_1 : ACS_LINK_2, &gap)) return ACS_OVERFLOW;
        }
        const struct AcsVec lo = {v.x + l.length * x.lo, v.y, v.z + l.length * z.lo};
        const struct AcsVec hi = {v.x + l.length * x.hi, v.y, v.z + l.length * z.hi};
        if (i == 0)
            tips = (struct AcsBox){lo, hi};
        else {
            tips.lo = (struct AcsVec){smaller(tips.lo.x, lo.x), smaller(tips.lo.y, lo.y),
                                      smaller(tips.lo.z, lo.z)};
            tips.hi = (struct AcsVec){larger(tips.hi.x, hi.x), larger(tips.hi.y, hi.y),
                                      larger(tips.hi.z, hi.z)};
        }
    }
    const struct AcsVec e = g->elevator_half;
    const struct AcsBox elevator = {
        {left + tips.lo.x - e.x, tips.lo.y - sway - e.y, h.lo + tips.lo.z - e.z},
        {right + tips.hi.x + e.x, tips.hi.y + sway + e.y, h.hi + tips.hi.z + e.z}};
    if (!inspect(g, elevator, ACS_ELEVATOR, &gap)) return ACS_OVERFLOW;
    gap.metres = larger(0, gap.metres - acs_guard(larger(scale, gap.metres)));
    *out = gap;
    return ACS_OK;
}
