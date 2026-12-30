#ifndef ACS_H
#define ACS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Simulation / bench tests only. SI units, monotonic timestamps in seconds.
// All arrays are caller-owned, immutable and live for the entire calibration.
enum AcsStatus {
    ACS_OK,
    ACS_BAD_CONFIG,
    ACS_BAD_TIME,
    ACS_STALE,
    ACS_SENSOR_FAULT,
    ACS_LOST_REFERENCE,
    ACS_AMBIGUOUS_WRAP,
    ACS_RATE_EXCEEDED,
    ACS_OVERFLOW,
    ACS_OUT_OF_RANGE,
    ACS_NEED_SAMPLE,
    ACS_INCONSISTENT_STOP,
    ACS_BAD_GEOMETRY,
    ACS_NO_BRAKING,
    ACS_NO_WORKSPACE,
    ACS_RESET_DENIED,
    ACS_STOP_REQUIRED,
    ACS_SELF_TEST_FAILED,
    ACS_CYCLE_OVERRUN
};

struct AcsKnot {
    double turns, height;
}; // Turns relative to calibration.
struct AcsHeight {
    double metres, error, time;
    enum AcsStatus status;
};
struct AcsHeightConfig {
    int counts_per_turn;   // Decoded counts per encoder revolution (K).
    double gear_ratio;     // Encoder revolutions per drum revolution (G).
    int count_sign;        // +1 if the counter increases on lift, -1 otherwise.
    int lines;             // Reeving ratio (n).
    double first_diameter; // First layer diameter at the rope centreline, m.
    double rope_diameter;  // Effective rope diameter, m.
    // Caller-owned cumulative end positions in drum turns, e.g. {10, 20, 30}.
    // Strictly increasing from zero. The last entry is the winding limit.
    const double *layer_ends;
    size_t layer_count;

    // Recorded together at calibration. Independent of control points H0..H4.
    int64_t reference_count;
    double reference_height; // m
    double reference_turns;  // Drum turns from winding origin.

    const double *layer_pitch; // Optional layer_count axial pitches (m/turn).
    // Alternative measured model. Include the point (0, reference_height).
    const struct AcsKnot *table;
    size_t table_count;
};

// error is the externally validated bound including load, calibration and rope effects.
struct AcsHeight acs_measure_height(const struct AcsHeightConfig *config, int64_t counts,
                                    double time, double error);

// Legacy scalar interface. No hardware wrap handling.
// Returns height in metres, or -1 for invalid inputs or an out-of-range result.
double acs_height_at(const struct AcsHeightConfig *config, int32_t counts);

// Original two-layer simulator interface. Direct coupling, zero reference.
double acs_height(int counts, int counts_per_turn, int lines, double first_diameter,
                  double rope_diameter, double turns_first_layer);

// Trigger distance including acceleration during latency, braking and reserve.
double acs_distance(double speed, double latency, double acceleration, double deceleration,
                    double reserve);

enum AcsResult {
    ACS_INVALID = -1,
    ACS_CLEAR = 0,
    ACS_OUTSIDE = 1,
    ACS_LOWER = 2,
    ACS_UPPER = 3,
    ACS_PLATFORM = 4
};

int acs_valid(double h0, double h1, double h2, double h3, double h4, double minimum_interval);

// Inspect one direction at a time. 0 checks only the current position.
// 'reach' bounds the horizontal reach of the links including the elevator.
int acs_check(double height, int direction, double distance, double error, double reach, double h0,
              double h1, double h2, double h3, double h4);

// Raw counter and independent diagnostics. healthy must include continuity,
// drive coupling and absence of reset. A plausible raw value cannot prove this.
struct AcsSample {
    uint32_t raw;
    double time;
    bool healthy, stop_confirmed;
};
struct AcsEncoderConfig {
    uint64_t modulus;              // e.g. 65536 for a 16-bit timer
    double max_rate, max_interval; // counts/s, s
    double time_error;             // per sample, s. Same clock as motion.
};
struct AcsEncoder {
    struct AcsEncoderConfig config;
    struct AcsSample last;
    int64_t counts;
    bool bound;
};
enum AcsStatus acs_encoder_bind(struct AcsEncoder *, struct AcsEncoderConfig,
                                struct AcsSample reference, int64_t counts);
enum AcsStatus acs_encoder_update(struct AcsEncoder *, struct AcsSample);

enum AcsDirection { ACS_UNCERTAIN, ACS_ASCENDING, ACS_DESCENDING, ACS_STOPPED };
struct AcsMotionConfig {
    double max_age, time_error; // s, per timestamp
    double acceleration_bound;  // maximum absolute acceleration, m/s²
    double extra_speed_error;   // m/s, residual error
};
struct AcsMotion {
    double time, interval, age, speed, error;
    double acceleration; // descriptive estimate only, never used as a braking bound
    bool has_acceleration;
    enum AcsDirection direction;
};
enum AcsStatus acs_motion(struct AcsMotionConfig, struct AcsHeight previous,
                          struct AcsHeight current, double now, bool stop_confirmed,
                          struct AcsMotion *out);

// Each profile must bound all loads, winding layers and modes in use.
struct AcsBrake {
    double brake_delay, acceleration, deceleration, reserve;
};
struct AcsStop {
    double speed, delay, peak, delay_distance, brake_distance, distance, time;
};
enum AcsStatus acs_stop(struct AcsBrake, double speed, double latency, struct AcsStop *out);

struct AcsZones {
    double h[5], error[5], minimum[4];
};
enum AcsArea { ACS_OUT_OF_BOUNDS, ACS_BOTTOM, ACS_FORBIDDEN, ACS_TOP };
struct AcsMargins {
    enum AcsArea area;
    double down, up; // usable only on ACS_BOTTOM / ACS_TOP
};
bool acs_zones_valid(const struct AcsZones *);
enum AcsStatus acs_margins(const struct AcsZones *, double height, double error,
                           struct AcsMargins *out);

struct AcsVec {
    double x, y, z;
};
struct AcsBox {
    struct AcsVec lo, hi;
};
struct AcsRange {
    double lo, hi;
};
struct AcsLink {
    struct AcsVec pivot; // relative to drive origin
    double length, radius, max_angular_speed;
};
// X points toward the platform, Z up. Link motion is in parallel XZ planes.
// Boxes include protrusions. All dimensions include mounting tolerances.
struct AcsGeometry {
    struct AcsBox drive; // local coordinates
    struct AcsLink links[2];
    struct AcsVec elevator_half;   // bound beyond both lower hinges in all orientations
    const struct AcsBox *platform; // world coordinates, including railings
    size_t platform_count;
    double clearance, extension_speed, lateral_sway, max_age;
    double extra_time; // residual motion after vertical braking
    double rollback;   // additional vertical travel in either direction
    // Verified upper bound on |vertical acceleration| throughout the forecast,
    // including deceleration (m/s²). Zero keeps the full stopping envelope.
    double max_vertical_acceleration;
};
struct AcsPose {
    double time;
    bool healthy;
    struct AcsRange extension, angle[2]; // measurement intervals, metres and radians
    // Independent guarantee that BOTH links and extension are held after
    // output_delay + extra_time and remain held throughout the vertical stop.
    // Never infer this from a stationary reading or an operator command.
    bool held_on_block;
};
enum AcsPart { ACS_DRIVE, ACS_LINK_1, ACS_LINK_2, ACS_ELEVATOR };
struct AcsGap {
    double metres; // lower bound on clearance over the whole sweep
    enum AcsPart part;
    size_t obstacle;
};
enum AcsStatus acs_clearance(const struct AcsGeometry *, const struct AcsPose *,
                             struct AcsRange heights, double horizon, struct AcsGap *out);

struct AcsConfig {
    struct AcsEncoderConfig encoder;
    struct AcsHeightConfig height;
    struct AcsMotionConfig motion;
    struct AcsBrake down, up;
    struct AcsZones zones;
    struct AcsGeometry geometry;
    double height_error, cycle_delay, output_delay; // cycle_delay also bounds step spacing
    double min_sample_interval;    // minimum measured dt, s. Must exceed 2*time_error
                                   // if either height or timestamp uncertainty is nonzero.
    double design_down, design_up; // design speeds BEFORE adding measurement uncertainty
    bool bounds_confirmed;         // explicit confirmation of validated model inputs
};
enum AcsHazard { ACS_DOWN_LIMIT = 1, ACS_UP_LIMIT = 2, ACS_BAD_AREA = 4, ACS_NEAR_PLATFORM = 8 };
enum AcsDecision { ACS_UNAVAILABLE, ACS_NO_THREAT, ACS_THREAT };
// First hazard set and first fault since init or a successful manual reset.
// A zero mask / ACS_OK means no such event. Times are detection times.
struct AcsTrip {
    unsigned hazards;
    double hazard_time;
    enum AcsStatus fault;
    double fault_time;
};
struct AcsAssessment {
    struct AcsTrip trip;
    bool cycle_overrun; // independent of a simultaneous sensor or timing error
    enum AcsDecision decision;
    enum AcsStatus status;
    unsigned hazards;                // bit mask, simultaneous hazards preserved
    bool blocked;                    // includes earlier requests
    double time, pose_time, horizon; // assessment, pose sample, prediction span (s)
    double pose_horizon;             // maximum time for link and extension travel (s)
    // Use the following calculations only when status == ACS_OK.
    struct AcsHeight height;
    struct AcsMotion motion;
    struct AcsStop down, up;
    struct AcsMargins margins;
    struct AcsGap gap;
};
struct AcsCore {
    const struct AcsConfig *config; // immutable until next calibration
    struct AcsEncoder encoder;
    struct AcsHeight previous, current;
    double last_check, last_pose, last_speed, last_interval;
    struct AcsTrip trip;
    double last_inhibit;
    bool have_pair, blocked;
};

// Cold start only. Binds the raw reading to height.reference_count and starts inhibited.
enum AcsStatus acs_init(struct AcsCore *, const struct AcsConfig *, struct AcsSample reference);
// On an initialized core, replace the calibration without discarding the active trip.
enum AcsStatus acs_rebind(struct AcsCore *, const struct AcsConfig *, struct AcsSample reference);
// On every cycle pass a new sample or NULL (age check), and the latest pose.
// Only ACS_NO_THREAT with blocked == false is clear for this model.
struct AcsAssessment acs_step(struct AcsCore *, const struct AcsSample *, const struct AcsPose *,
                              double now);
// Separate, one-shot manual request with a fresh assessment and external self-test.
enum AcsStatus acs_reset(struct AcsCore *, const struct AcsPose *, double now,
                         bool self_test_passed);
#endif
