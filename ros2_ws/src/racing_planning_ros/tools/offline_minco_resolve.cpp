// Bounded stdin/stdout harness for the exact production MINCO backend.
// No ROS node, publishers, flight commands or clearance authority.
#include <racing_planning/global_spline_minimum_jerk_candidate.hpp>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>

int main() {
  using namespace racing_planning;
  unsigned count = 0;
  if (!(std::cin >> count) || count == 0 || count > 20000) return 2;
  auto scalar = [](double & value) { return bool(std::cin >> value) && std::isfinite(value); };
  std::cout << std::setprecision(17);
  for (unsigned row = 0; row < count; ++row) {
    unsigned pieces = 0;
    if (!(std::cin >> pieces) || pieces < 1 || pieces > 4) return 2;
    MinimumJerkCandidateRequest request;
    for (double & v : request.start.translation.position) if (!scalar(v)) return 2;
    for (double & v : request.start.translation.velocity) if (!scalar(v)) return 2;
    // Unified candidates have zero boundary acceleration and constant yaw.
    // Position is independent of the constant yaw value, so use zero here.
    for (unsigned i = 0; i < pieces; ++i) {
      std::array<double, 3> point{};
      for (double & v : point) if (!scalar(v)) return 2;
      if (i + 1 == pieces) request.terminal.translation.position = point;
      else {
        request.interior_positions_m.push_back(point);
        request.interior_yaw_states.push_back({});
      }
    }
    double total = 0;
    for (unsigned i = 0; i < pieces; ++i) {
      double duration;
      if (!scalar(duration) || duration < .25 || duration > 3.) return 2;
      total += duration; request.piece_durations_s.push_back(duration);
    }
    if (total > 10.) return 2;
    const auto result = build_uncertified_global_spline_minimum_jerk_candidate(request);
    if (!result.candidate) { std::cout << int(result.status) << " 0\n"; continue; }
    const auto & trajectory = result.candidate->trajectory();
    const auto start = trajectory.sample_at(0.);
    const auto end = trajectory.sample_at(trajectory.duration_s());
    if (!start || !end) return 3;
    std::cout << int(result.status) << ' ' << 32 * pieces + 1;
    for (const auto & values : {start->translation.velocity, start->translation.acceleration,
                               end->translation.velocity, end->translation.acceleration})
      for (double v : values) std::cout << ' ' << v;
    double offset = 0;
    for (unsigned piece = 0; piece < pieces; ++piece) {
      const double duration = request.piece_durations_s[piece];
      for (unsigned k = piece ? 1 : 0; k <= 32; ++k) {
        const auto sample = trajectory.sample_at(std::min(trajectory.duration_s(), offset + duration * k / 32.));
        if (!sample) return 3;
        for (double v : sample->translation.position) std::cout << ' ' << v;
      }
      offset += duration;
    }
    std::cout << '\n';
  }
  return 0;
}
