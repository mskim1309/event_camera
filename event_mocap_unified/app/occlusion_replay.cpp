// Offline partial-visibility experiment. Uses the production classes unchanged.
// Usage: occlusion_replay JOBS.tsv
// Each whitespace-delimited job contains:
// marker calibration observations output hidden_ids start_us end_us ba_window seed
// Observations: timestamp_us count [id u v]... (one callback per line, even empty).
// hidden_ids is '-' or comma-separated IDs; interval is [start_us, end_us).
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <glog/logging.h>
#include "event_mocap/config_loader.hpp"
#include "event_mocap/pose_estimator.hpp"
#include "event_mocap/temporal_pose_filter.hpp"

struct Frame {
    emocap::Timestamp ts;
    std::vector<emocap::MarkerObservation> obs;
};

std::vector<Frame> loadFrames(const std::string& path) {
    std::ifstream input(path);
    if (!input) throw std::runtime_error("cannot open observations: " + path);
    std::vector<Frame> frames;
    std::string line;
    while (std::getline(input, line)) {
        std::istringstream row(line);
        Frame frame;
        int count;
        if (!(row >> frame.ts >> count) || count < 0 || count > 10000)
            throw std::runtime_error("invalid observation header: " + path);
        if (!frames.empty() && frame.ts <= frames.back().ts)
            throw std::runtime_error("timestamps must increase: " + path);
        std::set<std::uint32_t> seen;
        for (int i = 0; i < count; ++i) {
            emocap::MarkerObservation o;
            if (!(row >> o.id >> o.pt2d.x >> o.pt2d.y) ||
                !std::isfinite(o.pt2d.x) || !std::isfinite(o.pt2d.y) ||
                !seen.insert(o.id).second)
                throw std::runtime_error("invalid/duplicate observation: " + path);
            frame.obs.push_back(o);
        }
        std::string extra;
        if (row >> extra) throw std::runtime_error("extra observation fields: " + path);
        frames.push_back(std::move(frame));
    }
    if (frames.empty()) throw std::runtime_error("empty observations: " + path);
    return frames;
}

void writePose(std::ostream& out, const std::optional<emocap::Pose>& pose) {
    if (!pose) { out << ",,,,,,"; return; }
    const auto p = pose->position_world();
    out << ',' << p.x() << ',' << p.y() << ',' << p.z();
    for (int k = 0; k < 3; ++k) out << ',' << pose->rvec.at<double>(k);
}

int main(int argc, char** argv) {
    google::InitGoogleLogging(argv[0]);
    cv::setNumThreads(1);
    if (argc != 2) { std::cerr << "usage: occlusion_replay JOBS.tsv\n"; return 2; }
    try {
        std::ifstream jobs(argv[1]);
        if (!jobs) throw std::runtime_error("cannot open jobs manifest");
        std::string line, cached_path;
        std::vector<Frame> frames;
        int completed = 0;
        while (std::getline(jobs, line)) {
            if (line.empty() || line[0] == '#') continue;
            std::istringstream job(line);
            std::string marker_path, calib_path, obs_path, output_path, hidden_text;
            emocap::Timestamp start, end;
            int window, seed;
            if (!(job >> marker_path >> calib_path >> obs_path >> output_path >>
                  hidden_text >> start >> end >> window >> seed) || end <= start || window < 1)
                throw std::runtime_error("invalid job: " + line);
            std::string extra;
            if (job >> extra) throw std::runtime_error("extra job fields: " + line);
            if (obs_path != cached_path) { frames = loadFrames(obs_path); cached_path = obs_path; }
            const auto marker = emocap::loadActiveMarker(marker_path);
            const auto camera = emocap::loadCalibration(calib_path);
            emocap::PoseEstimator estimator(marker, camera, window);
            emocap::TemporalPoseFilter filter;  // production defaults, fixed for every job
            std::set<std::uint32_t> hidden;
            if (hidden_text != "-") {
                std::replace(hidden_text.begin(), hidden_text.end(), ',', ' ');
                std::istringstream ids(hidden_text);
                std::uint32_t id;
                while (ids >> id) {
                    if (!marker.count(id)) throw std::runtime_error("unknown hidden LED ID");
                    hidden.insert(id);
                }
                if (hidden.empty()) throw std::runtime_error("invalid hidden LED IDs");
            }
            cv::setRNGSeed(seed);
            std::ofstream output(output_path);
            if (!output) throw std::runtime_error("cannot open output: " + output_path);
            output << std::setprecision(17)
                   << "timestamp_us,input_count,visible_count,in_occlusion,pnp_available,"
                      "output_available,output_source,coplanar,candidate_solver,"
                      "consensus_max_residual_px,translation_accepted,rotation_accepted,filter_reset"
                      ",raw_x,raw_y,raw_z,raw_rx,raw_ry,raw_rz"
                      ",output_x,output_y,output_z,output_rx,output_ry,output_rz\n";
            for (const auto& frame : frames) {
                const bool during = frame.ts >= start && frame.ts < end;
                auto obs = frame.obs;
                if (during) obs.erase(std::remove_if(obs.begin(), obs.end(),
                    [&](const auto& o) { return hidden.count(o.id) != 0; }), obs.end());
                emocap::PoseEstimateDiagnostics diag;
                auto raw = estimator.estimate(frame.ts, obs, &diag);
                std::optional<emocap::Pose> filtered;
                emocap::TemporalPoseFilterDiagnostics fd;
                const char* source = "none";
                if (raw) {
                    auto result = filter.update(*raw);
                    filtered = result.pose;
                    fd = result.diagnostics;
                    source = "filtered_measurement";
                } else {
                    filtered = filter.predict(frame.ts);
                    if (filtered) source = "prediction";
                }
                double max_residual = -1;
                if (raw) for (const auto& c : diag.correspondences)
                    if (c.in_candidate_consensus && c.final_reprojection_available)
                        max_residual = std::max(max_residual, c.final_reprojection_error_px);
                output << frame.ts << ',' << frame.obs.size() << ',' << obs.size() << ','
                       << during << ',' << bool(raw) << ',' << bool(filtered) << ',' << source
                       << ',' << diag.geometry_coplanar << ',' << diag.candidate_solver << ',';
                if (max_residual >= 0) output << max_residual;
                output << ',' << fd.translation_accepted << ',' << fd.rotation_accepted << ',' << fd.reset;
                writePose(output, raw);
                writePose(output, filtered);
                output << '\n';
            }
            output.close();
            if (!output) throw std::runtime_error("failed to finish output: " + output_path);
            if (++completed % 10 == 0) std::cout << "completed " << completed << " jobs\n" << std::flush;
        }
        std::cout << "finished " << completed << " jobs\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n'; return 1;
    }
    return 0;
}
