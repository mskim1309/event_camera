// Replay measurements through the experimental 1 Euro position filter.
// Usage: adaptive_position_replay JOBS.tsv
// Jobs: input_txt output_csv minimum_cutoff_hz beta_hz_per_mm_s derivative_cutoff_hz
// Input: timestamp_us available x y z rx ry rz. All fields must be finite;
// unavailable rows conventionally use zero for the six unused pose fields.
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "event_mocap/adaptive_position_filter.hpp"

namespace {

struct Sample {
    std::int64_t timestamp_us = 0;
    bool available = false;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
};

std::vector<Sample> readSamples(const std::string& path) {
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
        Eigen::Vector3d rotation;
        if (!(row >> sample.timestamp_us >> available >> sample.position.x() >>
              sample.position.y() >> sample.position.z() >> rotation.x() >>
              rotation.y() >> rotation.z()) || sample.timestamp_us < 0 ||
            (available != 0 && available != 1) || !sample.position.allFinite() ||
            !rotation.allFinite())
            throw std::runtime_error("invalid measurement row " +
                                     std::to_string(line_number) + ": " + path);
        std::string extra;
        if (row >> extra) throw std::runtime_error("extra measurement fields: " + path);
        if (!samples.empty() && sample.timestamp_us <= samples.back().timestamp_us)
            throw std::runtime_error("timestamps must strictly increase: " + path);
        sample.available = available != 0;
        samples.push_back(sample);
    }
    if (input.bad()) throw std::runtime_error("failed reading input: " + path);
    if (samples.empty()) throw std::runtime_error("empty input: " + path);
    return samples;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "usage: adaptive_position_replay JOBS.tsv\n";
        return 2;
    }
    try {
        std::ifstream jobs(argv[1]);
        if (!jobs) throw std::runtime_error("cannot open jobs manifest");
        std::string line, cached_path;
        std::vector<Sample> samples;
        std::size_t completed = 0;
        while (std::getline(jobs, line)) {
            const auto start = line.find_first_not_of(" \t\r");
            if (start == std::string::npos || line[start] == '#') continue;
            std::istringstream row(line);
            std::string input_path, output_path;
            emocap::AdaptivePositionFilterConfig config;
            if (!(row >> input_path >> output_path >> config.minimum_cutoff_hz >>
                  config.speed_coefficient_hz_per_mm_s >> config.derivative_cutoff_hz) ||
                input_path == output_path)
                throw std::runtime_error("invalid job: " + line);
            std::string extra;
            if (row >> extra) throw std::runtime_error("extra job fields: " + line);
            emocap::AdaptivePositionFilter filter(config);
            if (input_path != cached_path) {
                samples = readSamples(input_path);
                cached_path = input_path;
            }
            std::ofstream output(output_path);
            if (!output) throw std::runtime_error("cannot open output: " + output_path);
            output << std::setprecision(17)
                   << "timestamp_us,input_available,output_available,reset,cutoff_hz,"
                      "speed_mm_s,output_x,output_y,output_z\n";
            for (const auto& sample : samples) {
                output << sample.timestamp_us << ',' << sample.available << ',' << sample.available;
                if (sample.available) {
                    const auto result = filter.update(sample.timestamp_us, sample.position);
                    output << ',' << result.reset << ',' << result.cutoff_hz << ','
                           << result.speed_mm_s << ',' << result.position.x() << ','
                           << result.position.y() << ',' << result.position.z();
                } else {
                    // Missing callbacks neither advance the last measurement
                    // timestamp nor produce a prediction or synthetic sample.
                    output << ",0,,,,,";
                }
                output << '\n';
            }
            output.close();
            if (!output) throw std::runtime_error("failed writing output: " + output_path);
            if (++completed % 25 == 0)
                std::cout << "completed " << completed << " jobs\n" << std::flush;
        }
        if (jobs.bad()) throw std::runtime_error("failed reading jobs manifest");
        if (!completed) throw std::runtime_error("empty jobs manifest");
        std::cout << "finished " << completed << " jobs\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
