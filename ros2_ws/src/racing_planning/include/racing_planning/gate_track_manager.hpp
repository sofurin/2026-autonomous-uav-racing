#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace racing_planning
{

enum class GateShape : std::uint8_t
{
  Unknown = 0U,
  Rectangle = 1U,
  Circle = 2U,
};

// The caller must express every center and normal passed to one manager in the
// same fixed world frame and supply timestamps in the same clock domain as
// update(now_s). This core does not transform frames, subscribe to ROS topics,
// or command the vehicle.
struct GateObservation
{
  GateShape shape{GateShape::Unknown};
  std::array<double, 3> center{};
  // Finite, nonzero world-frame plane-normal direction.
  std::array<double, 3> normal{};
  // Observation quality in [0, 1].
  double quality{0.0};
  bool partial{false};
  double stamp_s{0.0};
};

struct GateTrack
{
  std::uint64_t id{0U};
  GateShape shape{GateShape::Unknown};
  std::array<double, 3> center{};
  std::array<double, 3> normal{};
  double quality{0.0};
  bool last_observation_partial{false};
  double last_seen_s{0.0};
  std::size_t observation_count{0U};
  std::size_t full_observation_count{0U};
  bool confirmed{false};
};

struct GateTrackConfig
{
  double association_distance_m{0.75};
  std::size_t confirmations_required{3U};
  double max_age_s{2.0};
};

class GateTrackManager
{
public:
  explicit GateTrackManager(GateTrackConfig config = {});

  // Associates one batch of world-frame observations and then removes tracks
  // older than max_age_s. Invalid observations are ignored so one corrupt
  // detector candidate cannot discard the rest of a frame.
  void update(const std::vector<GateObservation> & observations, double now_s);

  const std::vector<GateTrack> & tracks() const noexcept;

private:
  void prune_expired(double now_s);

  GateTrackConfig config_{};
  std::vector<GateTrack> tracks_{};
  std::uint64_t next_track_id_{1U};
};

}  // namespace racing_planning
