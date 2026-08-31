#include "racing_planning/gate_track_manager.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace racing_planning
{
namespace
{

bool finite_vector(const std::array<double, 3> & value)
{
  return std::all_of(
    value.begin(), value.end(), [](const double component) {
      return std::isfinite(component);
    });
}

bool finite_nonzero_vector(const std::array<double, 3> & value)
{
  if (!finite_vector(value)) {
    return false;
  }
  const double squared_norm =
    value[0] * value[0] + value[1] * value[1] + value[2] * value[2];
  return std::isfinite(squared_norm) && squared_norm > 1e-12;
}

bool known_shape(const GateShape shape)
{
  return shape == GateShape::Rectangle || shape == GateShape::Circle;
}

bool valid_observation(const GateObservation & observation)
{
  return known_shape(observation.shape) &&
         finite_vector(observation.center) &&
         finite_nonzero_vector(observation.normal) &&
         std::isfinite(observation.quality) && observation.quality >= 0.0 &&
         observation.quality <= 1.0 &&
         std::isfinite(observation.stamp_s);
}

double squared_distance(
  const std::array<double, 3> & left, const std::array<double, 3> & right)
{
  const double dx = left[0] - right[0];
  const double dy = left[1] - right[1];
  const double dz = left[2] - right[2];
  return dx * dx + dy * dy + dz * dz;
}

auto observation_key(const GateObservation & observation)
{
  return std::tuple{
    static_cast<std::uint8_t>(observation.shape),
    observation.center[0], observation.center[1], observation.center[2],
    observation.normal[0], observation.normal[1], observation.normal[2],
    observation.stamp_s, observation.partial, observation.quality};
}

struct AssociationCandidate
{
  double squared_distance_m2{std::numeric_limits<double>::infinity()};
  std::size_t track_index{0U};
  std::size_t canonical_observation_index{0U};
};

}  // namespace

GateTrackManager::GateTrackManager(const GateTrackConfig config)
: config_(config)
{
  if (!std::isfinite(config_.association_distance_m) ||
    config_.association_distance_m <= 0.0)
  {
    throw std::invalid_argument("gate association distance must be finite and positive");
  }
  if (config_.confirmations_required == 0U) {
    throw std::invalid_argument("gate confirmations required must be positive");
  }
  if (!std::isfinite(config_.max_age_s) || config_.max_age_s < 0.0) {
    throw std::invalid_argument("gate track maximum age must be finite and nonnegative");
  }
}

void GateTrackManager::update(
  const std::vector<GateObservation> & observations, const double now_s)
{
  if (!std::isfinite(now_s)) {
    throw std::invalid_argument("gate track update time must be finite");
  }

  prune_expired(now_s);

  std::vector<std::size_t> observation_indices;
  observation_indices.reserve(observations.size());
  for (std::size_t index = 0U; index < observations.size(); ++index) {
    const double age_s = now_s - observations[index].stamp_s;
    if (valid_observation(observations[index]) && age_s >= 0.0 &&
      age_s <= config_.max_age_s) {
      observation_indices.push_back(index);
    }
  }
  std::sort(
    observation_indices.begin(), observation_indices.end(),
    [&observations](const std::size_t left, const std::size_t right) {
      return observation_key(observations[left]) < observation_key(observations[right]);
    });

  const double maximum_squared_distance =
    config_.association_distance_m * config_.association_distance_m;
  std::vector<AssociationCandidate> candidates;
  candidates.reserve(tracks_.size() * observation_indices.size());
  std::vector<bool> observation_superseded(observation_indices.size(), false);
  for (std::size_t canonical_index = 0U;
    canonical_index < observation_indices.size(); ++canonical_index)
  {
    const auto & observation = observations[observation_indices[canonical_index]];
    for (std::size_t track_index = 0U; track_index < tracks_.size(); ++track_index) {
      const auto & track = tracks_[track_index];
      if (track.shape != observation.shape) {
        continue;
      }
      const double distance = squared_distance(track.center, observation.center);
      if (distance > maximum_squared_distance) {
        continue;
      }
      if (observation.stamp_s <= track.last_seen_s) {
        observation_superseded[canonical_index] = true;
        continue;
      }
      if (observation.partial && !track.confirmed) {
        continue;
      }
      candidates.push_back({distance, track_index, canonical_index});
    }
  }

  std::sort(
    candidates.begin(), candidates.end(),
    [this](const AssociationCandidate & left, const AssociationCandidate & right) {
      return std::tuple{
        left.squared_distance_m2, tracks_[left.track_index].id,
        left.canonical_observation_index} <
             std::tuple{
        right.squared_distance_m2, tracks_[right.track_index].id,
        right.canonical_observation_index};
    });

  std::vector<bool> track_assigned(tracks_.size(), false);
  std::vector<bool> observation_assigned(observation_indices.size(), false);
  for (const auto & candidate : candidates) {
    if (track_assigned[candidate.track_index] ||
      observation_assigned[candidate.canonical_observation_index])
    {
      continue;
    }

    auto & track = tracks_[candidate.track_index];
    const auto & observation =
      observations[observation_indices[candidate.canonical_observation_index]];
    track_assigned[candidate.track_index] = true;
    observation_assigned[candidate.canonical_observation_index] = true;

    track.center = observation.center;
    track.normal = observation.normal;
    track.quality = observation.quality;
    track.last_observation_partial = observation.partial;
    track.last_seen_s = observation.stamp_s;
    ++track.observation_count;
    if (!observation.partial) {
      ++track.full_observation_count;
      track.confirmed =
        track.full_observation_count >= config_.confirmations_required;
    }
  }

  for (std::size_t canonical_index = 0U;
    canonical_index < observation_indices.size(); ++canonical_index)
  {
    if (observation_assigned[canonical_index] ||
      observation_superseded[canonical_index]) {
      continue;
    }
    const auto & observation = observations[observation_indices[canonical_index]];
    if (observation.partial) {
      continue;
    }
    GateTrack track{};
    track.id = next_track_id_++;
    track.shape = observation.shape;
    track.center = observation.center;
    track.normal = observation.normal;
    track.quality = observation.quality;
    track.last_observation_partial = false;
    track.last_seen_s = observation.stamp_s;
    track.observation_count = 1U;
    track.full_observation_count = 1U;
    track.confirmed = config_.confirmations_required == 1U;
    tracks_.push_back(track);
  }

  prune_expired(now_s);
}

const std::vector<GateTrack> & GateTrackManager::tracks() const noexcept
{
  return tracks_;
}

void GateTrackManager::prune_expired(const double now_s)
{
  tracks_.erase(
    std::remove_if(
      tracks_.begin(), tracks_.end(),
      [this, now_s](const GateTrack & track) {
        return now_s - track.last_seen_s > config_.max_age_s;
      }),
    tracks_.end());
}

}  // namespace racing_planning
