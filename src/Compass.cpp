#include "Compass.h"

#include <algorithm>
#include <cmath>

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kDeg = 180.0f / kPi;
constexpr float kRad = kPi / 180.0f;

float wrap_360(float d) {
    d = std::fmod(d, 360.0f);
    if (d < 0.0f) d += 360.0f;
    return d;
}

// Minimum spread (in raw mag units) along every axis before we consider the
// hard-iron calibration "done enough" to trust. The WitMotion mag reports in
// 16-bit raw counts scaled by 120/32768; requiring ~30 µT of spread per axis
// keeps us from declaring success after only a tiny wiggle.
constexpr float kMinCalibrationExtent = 30.0f;

// Deviation (deg) between the incoming heading and the smoothed heading that
// starts pushing the EMA toward `alphaFast_`. Below this we stay on `alpha_`.
constexpr float kSnapThresholdDeg = 6.0f;

// Maximum deviation (deg) used to normalise the snap weight. Beyond this the
// EMA is pinned at `alphaFast_` so the needle tracks very fast turns.
constexpr float kSnapSpanDeg      = 40.0f;

// Shortest signed angular difference in degrees (-180, 180].
float angle_diff(float a, float b) {
    float d = std::fmod(a - b + 540.0f, 360.0f) - 180.0f;
    return d;
}

}  // namespace

void Compass::update(const IMUSensor::Snapshot& s) {
    if (!s.hasMag && !s.hasAngle) return;

    // Hard- and soft-iron tracking. Only samples while the user is holding
    // the button. The bias is the ellipsoid centre; the per-axis scale
    // normalises the three axes to a common radius so an axis with a small
    // swing doesn't dominate the heading calculation.
    if (calibrating_ && s.hasMag) {
        if (calibSamples_ == 0) {
            magMin_ = glm::vec3(s.magX, s.magY, s.magZ);
            magMax_ = magMin_;
        } else {
            magMin_ = glm::min(magMin_, glm::vec3(s.magX, s.magY, s.magZ));
            magMax_ = glm::max(magMax_, glm::vec3(s.magX, s.magY, s.magZ));
        }
        ++calibSamples_;
        bias_ = 0.5f * (magMin_ + magMax_);
        glm::vec3 extent = magMax_ - magMin_;
        const float avg = (extent.x + extent.y + extent.z) / 3.0f;
        if (avg > 1.0f) {
            scale_.x = avg / std::max(extent.x, 1.0f);
            scale_.y = avg / std::max(extent.y, 1.0f);
            scale_.z = avg / std::max(extent.z, 1.0f);
        }
        calibrated_ = extent.x > kMinCalibrationExtent &&
                      extent.y > kMinCalibrationExtent &&
                      extent.z > kMinCalibrationExtent;
    }

    float targetDeg = 0.0f;
    bool  haveTarget = false;

    if (source_ == Source::Magnetometer && s.hasMag && s.hasAngle) {
        targetDeg = compute_tilt_compensated(s);
        haveTarget = std::isfinite(targetDeg);
    } else if (source_ == Source::ImuYaw && s.hasAngle) {
        // WitMotion reports yaw in [-180, 180] with +Z pointing down on many
        // parts. We flip the sign so that rotating the device clockwise from
        // above increases the heading — matching standard compass behaviour.
        targetDeg = -s.angZ;
        haveTarget = true;
    }

    if (!haveTarget) return;

    targetDeg = wrap_360(targetDeg + declinationDeg_);
    push_smoothed(targetDeg);
}

float Compass::compute_tilt_compensated(const IMUSensor::Snapshot& s) const {
    // Remove hard-iron bias and apply the per-axis soft-iron scale so the
    // three mag axes contribute on equal footing.
    float mx = (s.magX - bias_.x) * scale_.x;
    float my = (s.magY - bias_.y) * scale_.y;
    float mz = (s.magZ - bias_.z) * scale_.z;

    // Use the IMU's fused roll / pitch for tilt compensation — much smoother
    // than deriving them from accelerometer alone. WitMotion convention:
    //   angX = roll around X (positive = right-side-down)
    //   angY = pitch around Y (positive = nose-up)
    const float roll  = s.angX * kRad;
    const float pitch = s.angY * kRad;
    const float sr = std::sin(roll),  cr = std::cos(roll);
    const float sp = std::sin(pitch), cp = std::cos(pitch);

    // Rotate the body-frame mag vector back to the horizontal plane.
    const float Xh =  mx * cp + my * sr * sp + mz * cr * sp;
    const float Yh =  my * cr - mz * sr;

    const float headingRad = std::atan2(-Yh, Xh);
    return wrap_360(headingRad * kDeg);
}

void Compass::push_smoothed(float degrees) {
    const float rad = degrees * kRad;
    const float s = std::sin(rad);
    const float c = std::cos(rad);
    if (!initialized_) {
        sinEma_ = s;
        cosEma_ = c;
        initialized_ = true;
    } else {
        const float cur  = std::atan2(sinEma_, cosEma_) * kDeg;
        const float dev  = std::fabs(angle_diff(degrees, cur));
        const float t    = std::clamp((dev - kSnapThresholdDeg) /
                                      (kSnapSpanDeg - kSnapThresholdDeg),
                                      0.0f, 1.0f);
        const float a    = alpha_ + t * (alphaFast_ - alpha_);
        sinEma_ = (1.0f - a) * sinEma_ + a * s;
        cosEma_ = (1.0f - a) * cosEma_ + a * c;
    }
    headingDeg_ = wrap_360(std::atan2(sinEma_, cosEma_) * kDeg);
}

void Compass::start_calibration() {
    calibrating_  = true;
    calibSamples_ = 0;
    calibrated_   = false;
}

void Compass::stop_calibration() {
    calibrating_ = false;
}

void Compass::reset_calibration() {
    calibrating_ = false;
    calibrated_  = false;
    calibSamples_ = 0;
    magMin_ = glm::vec3(0.0f);
    magMax_ = glm::vec3(0.0f);
    bias_   = glm::vec3(0.0f);
    scale_  = glm::vec3(1.0f);
}

void Compass::set_smoothing(float alpha) {
    alpha_ = std::clamp(alpha, 0.01f, 1.0f);
}

const char* Compass::cardinal() const {
    if (!initialized_) return "--";
    // 16-point rose so the label matches real compasses.
    static const char* kRose[16] = {
        "N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE",
        "S", "SSW", "SW", "WSW", "W", "WNW", "NW", "NNW",
    };
    int idx = static_cast<int>(std::floor((headingDeg_ + 11.25f) / 22.5f)) & 0xF;
    return kRose[idx];
}
