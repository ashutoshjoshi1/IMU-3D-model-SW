#pragma once

#include "IMUSensor.h"

#include <glm/glm.hpp>

// Precise heading engine for the WitMotion IMU. Offers two heading sources:
//
//   1) Magnetometer (tilt-compensated) — raw HX/HY/HZ corrected for hard-iron
//      bias and rotated back to the horizontal plane using the IMU's current
//      roll / pitch. Works in any attitude, most accurate once calibrated.
//   2) IMU yaw — the onboard sensor-fusion output (angZ). Very smooth, but
//      drifts on 6-DOF units without mag fusion until the device moves.
//
// Hard-iron calibration: while `calibrating()` is true, the class tracks the
// running min/max of the three mag axes and turns the midpoint into a bias.
// For a clean calibration, rotate the sensor through all three axes.
class Compass {
public:
    enum class Source { Magnetometer, ImuYaw };

    void update(const IMUSensor::Snapshot& s);

    // Heading [0, 360). NaN until at least one valid sample arrives.
    float heading() const { return headingDeg_; }
    const char* cardinal() const;

    // Source selection.
    void   set_source(Source s) { source_ = s; }
    Source source() const { return source_; }

    // Hard-iron calibration.
    void start_calibration();
    void stop_calibration();
    void reset_calibration();
    bool calibrating() const { return calibrating_; }
    bool calibrated()  const { return calibrated_; }
    int  calibration_samples() const { return calibSamples_; }
    glm::vec3 bias()   const { return bias_; }
    glm::vec3 scale()  const { return scale_; }
    glm::vec3 extent() const { return magMax_ - magMin_; }

    // Magnetic declination in degrees (+E / -W). Added to magnetic heading to
    // obtain true heading. Default 0° — safe when you only care about
    // repeatable heading readings.
    void  set_declination(float deg) { declinationDeg_ = deg; }
    float declination() const { return declinationDeg_; }

    // EMA smoothing α ∈ (0, 1]. Smaller = smoother / laggier. The engine
    // automatically boosts responsiveness when a large heading change is
    // detected, so a small α remains snappy on fast turns.
    void  set_smoothing(float alpha);
    float smoothing() const { return alpha_; }

    bool has_reading() const { return initialized_; }

private:
    float compute_tilt_compensated(const IMUSensor::Snapshot& s) const;
    void  push_smoothed(float degrees);

    Source source_ = Source::Magnetometer;

    // Hard- and soft-iron state. `scale_` is the per-axis gain that rescales
    // each axis of the hard-iron-corrected mag vector so all three axes trace
    // out a sphere of the same radius (an approximation of a full ellipsoid
    // fit that covers the common case cheaply).
    glm::vec3 magMin_{ 0.0f};
    glm::vec3 magMax_{ 0.0f};
    glm::vec3 bias_{  0.0f};
    glm::vec3 scale_{ 1.0f};
    bool      calibrating_ = false;
    bool      calibrated_  = false;
    int       calibSamples_ = 0;

    // Declination + smoothing. alpha_ is the steady-state rate; alphaFast_
    // takes over when the incoming sample deviates from the smoothed heading
    // by more than kSnapThresholdDeg so the needle doesn't lag on fast turns.
    float declinationDeg_ = 0.0f;
    float alpha_          = 0.30f;
    float alphaFast_      = 0.65f;

    // EMA carrier tracked as sin/cos to avoid angle wrap-around near 0°/360°.
    float sinEma_     = 0.0f;
    float cosEma_     = 1.0f;
    float headingDeg_ = 0.0f;
    bool  initialized_ = false;
};
