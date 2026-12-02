// Replay pose measurements through the unchanged production temporal filter
// and a causal translation / geodesic-rotation exponential moving average.
// Usage: temporal_filter_replay JOBS.tsv
// Jobs (whitespace-delimited): input output accel_std measurement_std
//                             orientation_alpha orientation_beta tau_pos tau_rot
// Input: timestamp_us available x y z rx ry rz (world camera centre, world->camera).
// Unavailable samples must retain all six finite numeric fields, conventionally 0.
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <opencv2/calib3d.hpp>

#include "event_mocap/temporal_pose_filter.hpp"

namespace {

struct Sample {
    emocap::Timestamp ts = 0;
    bool available = false;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Vector3d rotation_vector = Eigen::Vector3d::Zero();
};

std::vector<Sample> loadSamples(const std::string& path) {
    std::ifstream input(path);
    if (!input) throw std::runtime_error("cannot open input: " + path);
    std::vector<Sample> samples;
    std::string line;
    std::size_t line_number = 0;
    while (std::getline(input, line)) {
        ++line_number;
        std::istringstream row(line);
        Sample sample;
        int available = -1;
        if (!(row >> sample.ts >> available >> sample.position.x() >> sample.position.y()
                  >> sample.position.z() >> sample.rotation_vector.x()
                  >> sample.rotation_vector.y() >> sample.rotation_vector.z()) ||
            (available != 0 && available != 1) || !sample.position.allFinite() ||
            !sample.rotation_vector.allFinite()) {
            throw std::runtime_error("invalid input row " + std::to_string(line_number) +
                                     ": " + path);
        }
        std::string extra;
        if (row >> extra) throw std::runtime_error("extra input fields: " + path);
        if (!samples.empty() && sample.ts <= samples.back().ts)
            throw std::runtime_error("timestamps must strictly increase: " + path);
        sample.available = available != 0;
        samples.push_back(sample);
    }
    if (input.bad()) throw std::runtime_error("failed to read input: " + path);
    if (samples.empty()) throw std::runtime_error("empty input: " + path);
    return samples;
}

emocap::Pose makePose(emocap::Timestamp ts, const Eigen::Vector3d& position,
                      const Eigen::Matrix3d& rotation) {
    cv::Mat R(3, 3, CV_64F);
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) R.at<double>(r, c) = rotation(r, c);
    emocap::Pose pose;
    pose.ts = ts;
    cv::Rodrigues(R, pose.rvec);
    const Eigen::Vector3d tvec = -rotation * position;
    pose.tvec = (cv::Mat_<double>(3, 1) << tvec.x(), tvec.y(), tvec.z());
    return pose;
}

emocap::Pose samplePose(const Sample& sample) {
    emocap::Pose pose;
    pose.ts = sample.ts;
    pose.rvec = (cv::Mat_<double>(3, 1) << sample.rotation_vector.x(),
                  sample.rotation_vector.y(), sample.rotation_vector.z());
    cv::Mat R;
    cv::Rodrigues(pose.rvec, R);
    const cv::Mat position = (cv::Mat_<double>(3, 1) << sample.position.x(),
                               sample.position.y(), sample.position.z());
    pose.tvec = -R * position;
    return pose;
}

// The time constants are in seconds; zero means raw measurement passthrough.
// Slerp follows the shortest SO(3) geodesic, including at Rodrigues branch cuts.
class ExponentialPoseAverage {
public:
    ExponentialPoseAverage(double tau_position, double tau_rotation)
        : tau_position_(tau_position), tau_rotation_(tau_rotation) {}

    emocap::Pose update(const emocap::Pose& measurement) {
        const long double gap_us = static_cast<long double>(measurement.ts) -
                                   static_cast<long double>(last_ts_);
        const Eigen::Vector3d position = measurement.position_world();
        const Eigen::Matrix3d rotation = measurement.R_wc();
        if (!initialized_ || !(gap_us > 0) || gap_us > 250000) {
            position_ = position;
            rotation_ = rotation;
            initialized_ = true;
        } else {
            const double dt = static_cast<double>(gap_us * 1e-6L);
            const double alpha_position = tau_position_ == 0 ? 1.0 :
                -std::expm1(-dt / tau_position_);
            const double alpha_rotation = tau_rotation_ == 0 ? 1.0 :
                -std::expm1(-dt / tau_rotation_);
            position_ += alpha_position * (position - position_);
            const Eigen::Quaterniond previous(rotation_);
            const Eigen::Quaterniond observed(rotation);
            rotation_ = previous.slerp(alpha_rotation, observed).normalized().toRotationMatrix();
        }
        last_ts_ = measurement.ts;
        return makePose(measurement.ts, position_, rotation_);
    }

private:
    double tau_position_;
    double tau_rotation_;
    bool initialized_ = false;
    emocap::Timestamp last_ts_ = 0;
    Eigen::Vector3d position_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d rotation_ = Eigen::Matrix3d::Identity();
};

void writePose(std::ostream& output, const std::optional<emocap::Pose>& pose) {
    if (!pose) { output << ",,,,,,"; return; }
    const auto position = pose->position_world();
    if (!position.allFinite()) throw std::runtime_error("non-finite output position");
    output << ',' << position.x() << ',' << position.y() << ',' << position.z();
    for (int k = 0; k < 3; ++k) {
        const double value = pose->rvec.at<double>(k);
        if (!std::isfinite(value)) throw std::runtime_error("non-finite output rotation");
        output << ',' << value;
    }
}

}  // namespace

int main(int argc, char** argv) {
    cv::setNumThreads(1);
    if (argc != 2) {
        std::cerr << "usage: temporal_filter_replay JOBS.tsv\n";
        return 2;
    }
    try {
        std::ifstream jobs(argv[1]);
        if (!jobs) throw std::runtime_error("cannot open jobs manifest");
        std::string line, cached_input;
        std::vector<Sample> samples;
        std::size_t completed = 0;
        while (std::getline(jobs, line)) {
            if (line.find_first_not_of(" \t\r") == std::string::npos ||
                line[line.find_first_not_of(" \t\r")] == '#') continue;
            std::istringstream job(line);
            std::string input_path, output_path;
            emocap::TemporalPoseFilterConfig config;
            double tau_position, tau_rotation;
            if (!(job >> input_path >> output_path >> config.process_accel_std_mm_s2
                      >> config.measurement_std_mm >> config.orientation_alpha
                      >> config.orientation_beta >> tau_position >> tau_rotation) ||
                !std::isfinite(config.process_accel_std_mm_s2) ||
                config.process_accel_std_mm_s2 <= 0 ||
                !std::isfinite(config.measurement_std_mm) || config.measurement_std_mm <= 0 ||
                !std::isfinite(config.orientation_alpha) || config.orientation_alpha < 0 ||
                config.orientation_alpha > 1 || !std::isfinite(config.orientation_beta) ||
                config.orientation_beta < 0 || !std::isfinite(tau_position) || tau_position < 0 ||
                !std::isfinite(tau_rotation) || tau_rotation < 0 || input_path == output_path)
                throw std::runtime_error("invalid job: " + line);
            std::string extra;
            if (job >> extra) throw std::runtime_error("extra job fields: " + line);
            if (input_path != cached_input) {
                samples = loadSamples(input_path);
                cached_input = input_path;
            }
            emocap::TemporalPoseFilter filter(config);
            ExponentialPoseAverage ema(tau_position, tau_rotation);
            std::ofstream output(output_path);
            if (!output) throw std::runtime_error("cannot open output: " + output_path);
            output << std::setprecision(17)
                   << "timestamp_us,input_available,filter_available,filter_source,filter_reset,"
                      "translation_accepted,rotation_accepted,ema_available"
                      ",filtered_x,filtered_y,filtered_z,filtered_rx,filtered_ry,filtered_rz"
                      ",ema_x,ema_y,ema_z,ema_rx,ema_ry,ema_rz\n";
            for (const Sample& sample : samples) {
                std::optional<emocap::Pose> filtered, averaged;
                emocap::TemporalPoseFilterDiagnostics diagnostics;
                const char* source = "none";
                if (sample.available) {
                    const auto measurement = samplePose(sample);
                    const auto result = filter.update(measurement);
                    filtered = result.pose;
                    diagnostics = result.diagnostics;
                    source = "filtered_measurement";
                    averaged = ema.update(measurement);
                } else {
                    filtered = filter.predict(sample.ts);
                    if (filtered) source = "prediction";
                }
                output << sample.ts << ',' << sample.available << ',' << bool(filtered) << ','
                       << source << ',' << diagnostics.reset << ','
                       << diagnostics.translation_accepted << ',' << diagnostics.rotation_accepted
                       << ',' << bool(averaged);
                writePose(output, filtered);
                writePose(output, averaged);
                output << '\n';
            }
            output.close();
            if (!output) throw std::runtime_error("failed to finish output: " + output_path);
            if (++completed % 25 == 0)
                std::cout << "completed " << completed << " jobs\n" << std::flush;
        }
        if (jobs.bad()) throw std::runtime_error("failed to read jobs manifest");
        if (!completed) throw std::runtime_error("empty jobs manifest");
        std::cout << "finished " << completed << " jobs\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
