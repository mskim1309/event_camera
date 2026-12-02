#pragma once

// Experimental, causal 1 Euro position filter. This class does not alter the
// production TemporalPoseFilter and does not extrapolate missing observations.
#include <cmath>
#include <cstdint>
#include <stdexcept>

#include <Eigen/Core>

namespace emocap {

struct AdaptivePositionFilterConfig {
    double minimum_cutoff_hz = 1.0;
    double speed_coefficient_hz_per_mm_s = 0.3;
    double derivative_cutoff_hz = 3.0;
    std::int64_t reset_gap_us = 250000;
};

struct AdaptivePositionFilterResult {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    bool reset = false;
    double cutoff_hz = 0.0;
    double speed_mm_s = 0.0;
};

class AdaptivePositionFilter {
public:
    explicit AdaptivePositionFilter(AdaptivePositionFilterConfig config = {})
        : config_(config) {
        if (!std::isfinite(config_.minimum_cutoff_hz) || config_.minimum_cutoff_hz <= 0 ||
            !std::isfinite(config_.speed_coefficient_hz_per_mm_s) ||
            config_.speed_coefficient_hz_per_mm_s < 0 ||
            !std::isfinite(config_.derivative_cutoff_hz) || config_.derivative_cutoff_hz <= 0 ||
            config_.reset_gap_us <= 0)
            throw std::invalid_argument("invalid adaptive position filter configuration");
    }

    AdaptivePositionFilterResult update(std::int64_t timestamp_us,
                                         const Eigen::Vector3d& measurement) {
        if (timestamp_us < 0 || !measurement.allFinite())
            throw std::invalid_argument("invalid adaptive position measurement");
        const long double gap_us = static_cast<long double>(timestamp_us) -
                                   static_cast<long double>(last_measurement_us_);
        if (initialized_ && !(gap_us > 0))
            throw std::invalid_argument("measurement timestamps must strictly increase");
        if (!initialized_ || gap_us > config_.reset_gap_us) {
            previous_measurement_ = measurement;
            position_ = measurement;
            velocity_.setZero();
            last_measurement_us_ = timestamp_us;
            initialized_ = true;
            return {position_, true, config_.minimum_cutoff_hz, 0.0};
        }

        const double dt = static_cast<double>(gap_us * 1e-6L);
        const Eigen::Vector3d derivative = (measurement - previous_measurement_) / dt;
        const double derivative_alpha = alpha(config_.derivative_cutoff_hz, dt);
        const Eigen::Vector3d velocity =
            velocity_ + derivative_alpha * (derivative - velocity_);
        const double speed = velocity.stableNorm();
        const double cutoff = config_.minimum_cutoff_hz +
            config_.speed_coefficient_hz_per_mm_s * speed;
        const Eigen::Vector3d position = position_ + alpha(cutoff, dt) *
            (measurement - position_);
        if (!derivative.allFinite() || !velocity.allFinite() || !std::isfinite(speed) ||
            !std::isfinite(cutoff) || !position.allFinite())
            throw std::runtime_error("non-finite adaptive position filter calculation");
        previous_measurement_ = measurement;
        position_ = position;
        velocity_ = velocity;
        last_measurement_us_ = timestamp_us;
        return {position_, false, cutoff, speed};
    }

private:
    static double alpha(double cutoff_hz, double dt_s) {
        // Backward-Euler first-order low-pass coefficient. This form remains
        // bounded when a finite cutoff times dt exceeds the double range.
        constexpr double two_pi = 6.283185307179586476925286766559;
        return 1.0 / (1.0 + 1.0 / (two_pi * cutoff_hz * dt_s));
    }

    AdaptivePositionFilterConfig config_;
    bool initialized_ = false;
    std::int64_t last_measurement_us_ = 0;
    Eigen::Vector3d previous_measurement_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d position_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d velocity_ = Eigen::Vector3d::Zero();
};

}  // namespace emocap
