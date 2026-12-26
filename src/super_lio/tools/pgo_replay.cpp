#include "super_lio/loop/backend.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <numeric>

int main(int argc, char** argv) {
  if (argc != 4) {
    std::cerr << "Usage: pgo_replay scans.lioframes loop.yaml new_output_directory\n";
    return 2;
  }
  try {
    if (std::filesystem::exists(argv[3])) throw std::runtime_error("Output already exists");
    std::ifstream input(argv[1], std::ios::binary);
    char header[8];
    if (!input.read(header, 8) || std::string(header, 8) != "SLIOFR01")
      throw std::runtime_error("Invalid LIO scan cache");
    super_loop::Backend backend(super_loop::loadOptions(argv[2]));
    super_loop::Frame frame;
    using Clock = std::chrono::steady_clock;
    const auto ms = [](Clock::time_point start) {
      return std::chrono::duration<double,std::milli>(Clock::now()-start).count();
    };
    std::vector<double> durations;
    double total = 0.;
    while (super_loop::readFrame(input, frame)) {
      const auto start = Clock::now();
      const bool key = backend.process(frame);
      const double elapsed = ms(start);
      if (key) durations.push_back(elapsed);
      total += elapsed;
    }
    const auto live_loops = backend.loopCount();
    const auto start = Clock::now();
    backend.finish();
    total += ms(start);
    backend.save(argv[3]);
    std::filesystem::copy_file(argv[2], std::filesystem::path(argv[3]) / "loop.yaml");
    std::sort(durations.begin(),durations.end());
    const auto frames = backend.samples().size();
    std::ofstream report(std::filesystem::path(argv[3]) / "stats.csv");
    report.exceptions(std::ios::failbit | std::ios::badbit);
    for (auto* out : {static_cast<std::ostream*>(&report), &std::cout}) {
      *out << "frames,keyframes,candidates,attempts,loops,total_ms,per_scan_ms,keyframe_p95_ms,keyframe_max_ms,online_loops\n"
           << frames << ',' << durations.size() << ',' << backend.candidateCount() << ','
           << backend.attempts().size() << ',' << backend.loopCount() << ',' << total << ','
           << total/frames << ',' << durations[std::size_t(std::ceil(.95 * durations.size())) - 1]
           << ',' << durations.back() << ',' << live_loops << '\n';
    }
    report.close();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "pgo_replay: " << e.what() << '\n';
    return 1;
  }
}
