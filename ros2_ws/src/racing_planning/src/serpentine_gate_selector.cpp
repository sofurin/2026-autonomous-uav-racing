#include "racing_planning/serpentine_gate_selector.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <numeric>
#include <stdexcept>
#include <utility>

namespace racing_planning
{
namespace
{

constexpr double kScoreTieEpsilon = 1.0e-12;
constexpr std::size_t kHardMaximumCandidateTracks = 64U;
constexpr std::size_t kHardMaximumHypotheses = 16384U;

bool finite(const double value)
{
  return std::isfinite(value);
}

template<std::size_t Size>
bool finite_array(const std::array<double, Size> & values)
{
  return std::all_of(values.begin(), values.end(), finite);
}

double distance_xy(
  const std::array<double, 3> & left, const std::array<double, 3> & right)
{
  return std::hypot(left[0] - right[0], left[1] - right[1]);
}

double distance_xy(
  const std::array<double, 2> & left, const std::array<double, 3> & right)
{
  return std::hypot(left[0] - right[0], left[1] - right[1]);
}

long double distance_xyz(
  const std::array<double, 3> & left, const std::array<double, 3> & right)
{
  const long double dx = static_cast<long double>(left[0]) -
    static_cast<long double>(right[0]);
  const long double dy = static_cast<long double>(left[1]) -
    static_cast<long double>(right[1]);
  const long double dz = static_cast<long double>(left[2]) -
    static_cast<long double>(right[2]);
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

bool rebind_is_possible(
  const std::array<double, 3> & locked_center, const GateTrack & track,
  const double rebind_radius_m)
{
  const long double nominal_distance = distance_xyz(locked_center, track.center);
  const long double possible_reach =
    static_cast<long double>(rebind_radius_m) +
    static_cast<long double>(track.center_error_radius_m);
  return std::isfinite(nominal_distance) &&
         std::isfinite(possible_reach) && nominal_distance <= possible_reach;
}

bool rebind_is_certainly_compatible(
  const std::array<double, 3> & locked_center, const GateTrack & track,
  const double rebind_radius_m)
{
  const long double nominal_distance = distance_xyz(locked_center, track.center);
  const long double worst_case_distance = nominal_distance +
    static_cast<long double>(track.center_error_radius_m);
  return std::isfinite(worst_case_distance) &&
         worst_case_distance <= static_cast<long double>(rebind_radius_m);
}

struct ProjectedTrack
{
  const GateTrack * track{nullptr};
  double along_m{0.0};
  double lateral_m{0.0};
};

struct LegHypothesis
{
  std::vector<ProjectedTrack> ordered{};
  double mean_lateral_m{0.0};
  double first_along_m{0.0};
  double last_along_m{0.0};
  double score{0.0};
};

}  // namespace

SerpentineGateSelector::SerpentineGateSelector(
  SerpentineCourseConfig config, CourseFrame course_frame)
: config_(std::move(config)), course_frame_(course_frame),
  leg_anchor_(course_frame.start_position)
{
  const auto positive_finite = [](const double value) {
      return finite(value) && value > 0.0;
    };
  const auto nonnegative_finite = [](const double value) {
      return finite(value) && value >= 0.0;
    };

  if (config_.leg_gate_counts.empty() ||
    std::any_of(
      config_.leg_gate_counts.begin(), config_.leg_gate_counts.end(),
      [](const std::size_t count) {return count == 0U;}))
  {
    throw std::invalid_argument("leg_gate_counts must contain only positive counts");
  }
  const bool has_sweep_direction =
    config_.sweep_lateral_sign == -1 || config_.sweep_lateral_sign == 1;
  if ((config_.leg_gate_counts.size() > 1U && !has_sweep_direction) ||
    (config_.leg_gate_counts.size() == 1U &&
    config_.sweep_lateral_sign != 0 && !has_sweep_direction))
  {
    throw std::invalid_argument("sweep_lateral_sign must define multi-leg sweep direction");
  }
  const auto largest_leg = *std::max_element(
    config_.leg_gate_counts.begin(), config_.leg_gate_counts.end());
  if (config_.maximum_candidate_tracks < largest_leg) {
    throw std::invalid_argument("maximum_candidate_tracks is smaller than a configured leg");
  }
  if (config_.maximum_candidate_tracks > kHardMaximumCandidateTracks ||
    config_.maximum_hypotheses == 0U ||
    config_.maximum_hypotheses > kHardMaximumHypotheses)
  {
    throw std::invalid_argument("serpentine resource limit exceeds hard safety cap");
  }
  if (!nonnegative_finite(config_.minimum_track_quality) ||
    config_.minimum_track_quality > 1.0 ||
    !nonnegative_finite(config_.maximum_track_age_s) ||
    !positive_finite(config_.maximum_row_lateral_residual_m) ||
    !positive_finite(config_.minimum_gate_spacing_m) ||
    !positive_finite(config_.maximum_gate_spacing_m) ||
    config_.minimum_gate_spacing_m >= config_.maximum_gate_spacing_m ||
    !positive_finite(config_.maximum_initial_lateral_offset_m) ||
    !nonnegative_finite(config_.minimum_inter_leg_lateral_offset_m) ||
    !positive_finite(config_.maximum_inter_leg_lateral_offset_m) ||
    config_.minimum_inter_leg_lateral_offset_m >=
    config_.maximum_inter_leg_lateral_offset_m ||
    !positive_finite(config_.maximum_transition_distance_m) ||
    !nonnegative_finite(config_.maximum_first_gate_backward_m) ||
    !positive_finite(config_.maximum_leg_heading_error_rad) ||
    config_.maximum_leg_heading_error_rad >= 1.5707963267948966 ||
    !nonnegative_finite(config_.minimum_hypothesis_score_margin) ||
    !positive_finite(config_.target_rebind_radius_m) ||
    !positive_finite(config_.completed_exclusion_radius_m) ||
    config_.completed_exclusion_radius_m < config_.target_rebind_radius_m ||
    config_.target_rebind_radius_m >= config_.minimum_gate_spacing_m ||
    config_.completed_exclusion_radius_m >= config_.minimum_gate_spacing_m ||
    !finite_array(course_frame_.start_position) ||
    !finite(course_frame_.start_heading_rad) ||
    course_frame_.expected_tracker_source_instance == 0U ||
    course_frame_.world_frame_epoch == 0U ||
    course_frame_.monotonic_clock_epoch == 0U)
  {
    throw std::invalid_argument("invalid serpentine course configuration");
  }
  if (config_.leg_gate_counts.size() > 1U &&
    (config_.maximum_initial_lateral_offset_m >=
    config_.minimum_inter_leg_lateral_offset_m ||
    config_.maximum_inter_leg_lateral_offset_m >=
    2.0 * config_.minimum_inter_leg_lateral_offset_m))
  {
    throw std::invalid_argument("leg corridor ranges overlap");
  }
}

SerpentineSelection SerpentineGateSelector::select(
  const GateTrackSnapshot & snapshot)
{
  if (reset_required_) {
    return {SerpentineSelectionStatus::ResetRequired, std::nullopt};
  }
  if (!snapshot.valid()) {
    revoke_target_authority();
    return {SerpentineSelectionStatus::InvalidInput, std::nullopt};
  }
  if (snapshot.tracker_source_instance() !=
    course_frame_.expected_tracker_source_instance ||
    snapshot.world_frame_epoch() != course_frame_.world_frame_epoch ||
    snapshot.monotonic_clock_epoch() !=
    course_frame_.monotonic_clock_epoch)
  {
    reset_required_ = true;
    revoke_target_authority();
    return {SerpentineSelectionStatus::ResetRequired, std::nullopt};
  }
  if (has_snapshot_cursor_ &&
    (snapshot.batch_revision() < last_snapshot_batch_revision_ ||
    snapshot.snapshot_time_s() < last_snapshot_time_s_ ||
    (snapshot.batch_revision() == last_snapshot_batch_revision_ &&
    snapshot.snapshot_time_s() != last_snapshot_time_s_)))
  {
    reset_required_ = true;
    revoke_target_authority();
    return {SerpentineSelectionStatus::ResetRequired, std::nullopt};
  }
  has_snapshot_cursor_ = true;
  last_snapshot_batch_revision_ = snapshot.batch_revision();
  last_snapshot_time_s_ = snapshot.snapshot_time_s();
  return select_tracks(snapshot.tracks(), snapshot.snapshot_time_s());
}

SerpentineSelection SerpentineGateSelector::select_tracks(
  const std::vector<GateTrack> & tracks, const double now_s)
{
  if (reset_required_) {
    return {SerpentineSelectionStatus::ResetRequired, std::nullopt};
  }
  if (!finite(now_s)) {
    revoke_target_authority();
    return {SerpentineSelectionStatus::InvalidInput, std::nullopt};
  }
  if (course_complete()) {
    return {SerpentineSelectionStatus::CourseComplete, std::nullopt};
  }

  const auto eligible = eligible_tracks(tracks, now_s);
  const auto duplicate_id = std::adjacent_find(
    eligible.begin(), eligible.end(),
    [](const GateTrack * left, const GateTrack * right) {return left->id == right->id;});
  if (duplicate_id != eligible.end()) {
    revoke_target_authority();
    return {SerpentineSelectionStatus::Ambiguous, std::nullopt};
  }
  if (eligible.size() > config_.maximum_candidate_tracks) {
    revoke_target_authority();
    return {SerpentineSelectionStatus::Ambiguous, std::nullopt};
  }
  if (active_leg_plan_.empty()) {
    return infer_and_lock_current_leg(eligible, now_s);
  }
  return resolve_active_target(eligible, now_s);
}

CrossingResult SerpentineGateSelector::confirm_crossing(
  const VerifiedGateCrossing & crossing)
{
  if (course_complete()) {
    return CrossingResult::CourseComplete;
  }
  if (!target_has_been_presented_ || active_leg_plan_.empty()) {
    return CrossingResult::NoActiveTarget;
  }
  if (!crossing.plane_crossing_verified) {
    return CrossingResult::NotVerified;
  }
  if (crossing.world_frame_epoch != course_frame_.world_frame_epoch) {
    return CrossingResult::WrongEpoch;
  }
  const auto & active = active_leg_plan_.at(current_slot_index_);
  if (crossing.slot != active.slot) {
    return CrossingResult::WrongSlot;
  }
  if (crossing.track_id != active.track_id) {
    return CrossingResult::WrongTrack;
  }
  if (!finite(crossing.stamp_s) || crossing.stamp_s < target_ready_since_s_ ||
    crossing.stamp_s > target_valid_until_s_)
  {
    return CrossingResult::StaleEvent;
  }

  completed_track_ids_.push_back(active.track_id);
  completed_centers_.push_back(active.locked_center);
  ++completed_gate_count_;
  revoke_target_authority();

  if (current_slot_index_ + 1U < active_leg_plan_.size()) {
    ++current_slot_index_;
    return CrossingResult::Accepted;
  }

  leg_anchor_ = {active.locked_center[0], active.locked_center[1]};
  ++current_leg_index_;
  current_slot_index_ = 0U;
  active_leg_plan_.clear();
  return CrossingResult::Accepted;
}

void SerpentineGateSelector::reset(const CourseFrame course_frame)
{
  if (!finite_array(course_frame.start_position) ||
    !finite(course_frame.start_heading_rad) ||
    course_frame.expected_tracker_source_instance == 0U ||
    course_frame.world_frame_epoch == 0U ||
    course_frame.monotonic_clock_epoch == 0U)
  {
    throw std::invalid_argument("invalid course frame");
  }
  course_frame_ = course_frame;
  leg_anchor_ = course_frame.start_position;
  current_leg_index_ = 0U;
  current_slot_index_ = 0U;
  completed_gate_count_ = 0U;
  active_leg_plan_.clear();
  completed_track_ids_.clear();
  completed_centers_.clear();
  revoke_target_authority();
  has_snapshot_cursor_ = false;
  last_snapshot_batch_revision_ = 0U;
  last_snapshot_time_s_ = 0.0;
  reset_required_ = false;
}

std::size_t SerpentineGateSelector::completed_gate_count() const noexcept
{
  return completed_gate_count_;
}

bool SerpentineGateSelector::course_complete() const noexcept
{
  return current_leg_index_ >= config_.leg_gate_counts.size();
}

bool SerpentineGateSelector::track_is_eligible(
  const GateTrack & track, const double now_s) const
{
  const double normal_norm_squared =
    track.normal[0] * track.normal[0] +
    track.normal[1] * track.normal[1] +
    track.normal[2] * track.normal[2];
  if (track.id == 0U || !track.confirmed || track.last_observation_partial ||
    !finite_array(track.center) || !finite_array(track.normal) ||
    !finite(normal_norm_squared) || normal_norm_squared <= 1.0e-12 ||
    track.geometry_revision == 0U ||
    !finite(track.center_error_radius_m) || track.center_error_radius_m < 0.0 ||
    !finite(track.normal_angle_error_rad) || track.normal_angle_error_rad < 0.0 ||
    !finite(track.quality) || track.quality < config_.minimum_track_quality ||
    track.quality > 1.0 || !finite(track.last_seen_s) ||
    track.last_seen_s > now_s || now_s - track.last_seen_s > config_.maximum_track_age_s)
  {
    return false;
  }
  if (std::find(
      completed_track_ids_.begin(), completed_track_ids_.end(), track.id) !=
    completed_track_ids_.end())
  {
    return false;
  }
  return std::none_of(
    completed_centers_.begin(), completed_centers_.end(),
    [&track, this](const std::array<double, 3> & center) {
      return distance_xy(center, track.center) <= config_.completed_exclusion_radius_m;
    });
}

std::vector<const GateTrack *> SerpentineGateSelector::eligible_tracks(
  const std::vector<GateTrack> & tracks, const double now_s) const
{
  std::vector<const GateTrack *> result;
  result.reserve(std::min(tracks.size(), config_.maximum_candidate_tracks + 1U));
  for (const auto & track : tracks) {
    if (track_is_eligible(track, now_s)) {
      result.push_back(&track);
      if (result.size() > config_.maximum_candidate_tracks) {
        break;
      }
    }
  }
  std::sort(
    result.begin(), result.end(),
    [](const GateTrack * left, const GateTrack * right) {return left->id < right->id;});
  return result;
}

SerpentineSelection SerpentineGateSelector::infer_and_lock_current_leg(
  const std::vector<const GateTrack *> & tracks, const double now_s)
{
  const std::size_t required = config_.leg_gate_counts.at(current_leg_index_);
  if (tracks.size() < required) {
    return {SerpentineSelectionStatus::NeedMoreEvidence, std::nullopt};
  }

  const double heading = course_frame_.start_heading_rad +
    (current_leg_index_ % 2U == 0U ? 0.0 : 3.14159265358979323846);
  const std::array<double, 2> direction{std::cos(heading), std::sin(heading)};
  const std::array<double, 2> lateral_direction{-direction[1], direction[0]};
  std::vector<ProjectedTrack> projected;
  projected.reserve(tracks.size());
  for (const auto * track : tracks) {
    const double dx = track->center[0] - leg_anchor_[0];
    const double dy = track->center[1] - leg_anchor_[1];
    if (!finite(dx) || !finite(dy)) {
      continue;
    }
    const double along_m = dx * direction[0] + dy * direction[1];
    const double lateral_m = dx * lateral_direction[0] + dy * lateral_direction[1];
    if (finite(along_m) && finite(lateral_m)) {
      projected.push_back({track, along_m, lateral_m});
    }
  }
  if (projected.size() < required) {
    return {SerpentineSelectionStatus::NeedMoreEvidence, std::nullopt};
  }

  std::vector<LegHypothesis> hypotheses;
  std::vector<std::size_t> chosen;
  chosen.reserve(required);
  std::size_t evaluated_hypotheses = 0U;
  bool hypothesis_budget_exhausted = false;
  std::function<void(std::size_t)> enumerate = [&](const std::size_t next) {
      if (hypothesis_budget_exhausted) {
        return;
      }
      if (chosen.size() == required) {
        if (evaluated_hypotheses >= config_.maximum_hypotheses) {
          hypothesis_budget_exhausted = true;
          return;
        }
        ++evaluated_hypotheses;
        LegHypothesis hypothesis;
        hypothesis.ordered.reserve(required);
        for (const auto index : chosen) {
          hypothesis.ordered.push_back(projected[index]);
        }
        std::sort(
          hypothesis.ordered.begin(), hypothesis.ordered.end(),
          [](const ProjectedTrack & left, const ProjectedTrack & right) {
            if (left.along_m != right.along_m) {
              return left.along_m < right.along_m;
            }
            return left.track->id < right.track->id;
          });

        const long double lateral_sum = std::accumulate(
          hypothesis.ordered.begin(), hypothesis.ordered.end(), 0.0L,
          [](const long double sum, const ProjectedTrack & candidate) {
            return sum + static_cast<long double>(candidate.lateral_m);
          });
        hypothesis.mean_lateral_m = static_cast<double>(
          lateral_sum / static_cast<long double>(required));
        if (!finite(hypothesis.mean_lateral_m)) {
          return;
        }
        double squared_residual_sum = 0.0;
        double mean_quality = 0.0;
        for (const auto & candidate : hypothesis.ordered) {
          const double residual = std::abs(
            candidate.lateral_m - hypothesis.mean_lateral_m);
          if (!finite(residual) ||
            residual > config_.maximum_row_lateral_residual_m)
          {
            return;
          }
          squared_residual_sum += residual * residual;
          mean_quality += candidate.track->quality;
        }

        const double absolute_lateral = std::abs(hypothesis.mean_lateral_m);
        double lateral_progress = absolute_lateral;
        if (current_leg_index_ == 0U) {
          if (absolute_lateral > config_.maximum_initial_lateral_offset_m) {
            return;
          }
        } else {
          const int expected_lateral_sign = current_leg_index_ % 2U == 0U ?
            config_.sweep_lateral_sign : -config_.sweep_lateral_sign;
          lateral_progress = hypothesis.mean_lateral_m *
            static_cast<double>(expected_lateral_sign);
          if (!finite(lateral_progress) ||
            lateral_progress < config_.minimum_inter_leg_lateral_offset_m ||
            lateral_progress > config_.maximum_inter_leg_lateral_offset_m)
          {
            return;
          }
        }

        hypothesis.first_along_m = hypothesis.ordered.front().along_m;
        hypothesis.last_along_m = hypothesis.ordered.back().along_m;
        if (hypothesis.first_along_m < -config_.maximum_first_gate_backward_m ||
          distance_xy(leg_anchor_, hypothesis.ordered.front().track->center) >
          config_.maximum_transition_distance_m)
        {
          return;
        }

        std::vector<double> spacings;
        for (std::size_t index = 1U; index < hypothesis.ordered.size(); ++index) {
          const double spacing = hypothesis.ordered[index].along_m -
            hypothesis.ordered[index - 1U].along_m;
          if (!finite(spacing) || spacing < config_.minimum_gate_spacing_m ||
            spacing > config_.maximum_gate_spacing_m)
          {
            return;
          }
          spacings.push_back(spacing);
        }

        double heading_error = 0.0;
        if (hypothesis.ordered.size() > 1U) {
          const auto & first = hypothesis.ordered.front().track->center;
          const auto & last = hypothesis.ordered.back().track->center;
          const double row_dx = last[0] - first[0];
          const double row_dy = last[1] - first[1];
          if (!finite(row_dx) || !finite(row_dy)) {
            return;
          }
          heading_error = std::abs(
            std::atan2(
              row_dx * direction[1] - row_dy * direction[0],
              row_dx * direction[0] + row_dy * direction[1]));
          if (!finite(heading_error) ||
            heading_error > config_.maximum_leg_heading_error_rad)
          {
            return;
          }
        }

        const double rms_residual = std::sqrt(
          squared_residual_sum / static_cast<double>(required));
        double spacing_variation = 0.0;
        if (spacings.size() > 1U) {
          const double mean_spacing = std::accumulate(
            spacings.begin(), spacings.end(), 0.0) /
            static_cast<double>(spacings.size());
          double variance = 0.0;
          for (const double spacing : spacings) {
            const double error = spacing - mean_spacing;
            variance += error * error;
          }
          spacing_variation = std::sqrt(
            variance / static_cast<double>(spacings.size())) / mean_spacing;
        }
        mean_quality /= static_cast<double>(required);
        const double lateral_scale = current_leg_index_ == 0U ?
          config_.maximum_initial_lateral_offset_m :
          config_.maximum_inter_leg_lateral_offset_m;
        hypothesis.score =
          distance_xy(leg_anchor_, hypothesis.ordered.front().track->center) /
          config_.maximum_transition_distance_m +
          lateral_progress / lateral_scale +
          rms_residual / config_.maximum_row_lateral_residual_m +
          heading_error / config_.maximum_leg_heading_error_rad +
          0.5 * spacing_variation + 0.25 * (1.0 - mean_quality);
        if (!finite(hypothesis.score)) {
          return;
        }
        hypotheses.push_back(std::move(hypothesis));
        return;
      }
      const std::size_t remaining = required - chosen.size();
      for (std::size_t index = next; index + remaining <= projected.size(); ++index) {
        chosen.push_back(index);
        enumerate(index + 1U);
        chosen.pop_back();
        if (hypothesis_budget_exhausted) {
          break;
        }
      }
    };
  enumerate(0U);

  if (hypothesis_budget_exhausted) {
    return {SerpentineSelectionStatus::Ambiguous, std::nullopt};
  }

  if (hypotheses.empty()) {
    return {SerpentineSelectionStatus::NeedMoreEvidence, std::nullopt};
  }
  std::sort(
    hypotheses.begin(), hypotheses.end(),
    [](const LegHypothesis & left, const LegHypothesis & right) {
      if (left.score != right.score) {
        return left.score < right.score;
      }
      for (std::size_t index = 0U; index < left.ordered.size(); ++index) {
        if (left.ordered[index].track->id != right.ordered[index].track->id) {
          return left.ordered[index].track->id < right.ordered[index].track->id;
        }
      }
      return false;
    });
  const auto & best = hypotheses.front();
  if (hypotheses.size() > 1U &&
    hypotheses[1U].score - best.score <=
    config_.minimum_hypothesis_score_margin + kScoreTieEpsilon)
  {
    return {SerpentineSelectionStatus::Ambiguous, std::nullopt};
  }

  for (const auto & candidate : projected) {
    const bool selected = std::any_of(
      best.ordered.begin(), best.ordered.end(),
      [&candidate](const ProjectedTrack & member) {
        return member.track->id == candidate.track->id;
      });
    if (!selected &&
      std::abs(candidate.lateral_m - best.mean_lateral_m) <=
      config_.maximum_row_lateral_residual_m &&
      candidate.along_m >= best.first_along_m - config_.maximum_gate_spacing_m &&
      candidate.along_m <= best.last_along_m + config_.maximum_gate_spacing_m)
    {
      return {SerpentineSelectionStatus::Ambiguous, std::nullopt};
    }
  }

  active_leg_plan_.clear();
  active_leg_plan_.reserve(best.ordered.size());
  for (std::size_t slot_index = 0U; slot_index < best.ordered.size(); ++slot_index) {
    const auto * track = best.ordered[slot_index].track;
    active_leg_plan_.push_back(
      {{current_leg_index_, slot_index, course_index(current_leg_index_, slot_index)},
        track->id, track->center, false});
  }
  current_slot_index_ = 0U;
  revoke_target_authority();
  return resolve_active_target(tracks, now_s);
}

SerpentineSelection SerpentineGateSelector::resolve_active_target(
  const std::vector<const GateTrack *> & tracks, const double now_s)
{
  if (active_leg_plan_.empty() || current_slot_index_ >= active_leg_plan_.size()) {
    revoke_target_authority();
    return {SerpentineSelectionStatus::NeedMoreEvidence, std::nullopt};
  }
  auto & active = active_leg_plan_[current_slot_index_];
  const GateTrack * exact = nullptr;
  std::vector<const GateTrack *> possible;
  std::vector<const GateTrack *> compatible;
  bool geometric_conflict = false;
  for (const auto * track : tracks) {
    if (!rebind_is_possible(
        active.locked_center, *track, config_.target_rebind_radius_m))
    {
      continue;
    }

    bool reserved_for_other_slot = false;
    bool overlaps_other_slot = false;
    for (std::size_t index = current_slot_index_ + 1U;
      index < active_leg_plan_.size(); ++index)
    {
      const auto & other = active_leg_plan_[index];
      reserved_for_other_slot = reserved_for_other_slot || track->id == other.track_id;
      overlaps_other_slot = overlaps_other_slot ||
        rebind_is_possible(
        other.locked_center, *track, config_.target_rebind_radius_m);
    }
    if (reserved_for_other_slot || overlaps_other_slot) {
      geometric_conflict = true;
      continue;
    }
    possible.push_back(track);
    if (rebind_is_certainly_compatible(
        active.locked_center, *track, config_.target_rebind_radius_m))
    {
      compatible.push_back(track);
      if (track->id == active.track_id) {
        exact = track;
      }
    }
  }

  if (possible.size() > 1U || compatible.size() > 1U || geometric_conflict) {
    revoke_target_authority();
    return {SerpentineSelectionStatus::Ambiguous, std::nullopt};
  }

  if (possible.empty() || compatible.empty()) {
    revoke_target_authority();
    return {SerpentineSelectionStatus::ReacquirePending, std::nullopt};
  }

  const GateTrack * resolved = exact;
  bool rebound_event = false;
  if (resolved == nullptr) {
    resolved = compatible.front();
    active.track_id = resolved->id;
    active.rebound = true;
    rebound_event = true;
  }

  if (!target_has_been_presented_ || rebound_event) {
    target_ready_since_s_ = now_s;
  }
  target_has_been_presented_ = true;
  target_valid_until_s_ = resolved->last_seen_s + config_.maximum_track_age_s;
  return {
    SerpentineSelectionStatus::TargetReady,
    SerpentineTarget{active.slot, *resolved, active.locked_center, active.rebound}};
}

std::size_t SerpentineGateSelector::course_index(
  const std::size_t leg_index, const std::size_t slot_index) const
{
  return std::accumulate(
    config_.leg_gate_counts.begin(),
    config_.leg_gate_counts.begin() + static_cast<std::ptrdiff_t>(leg_index),
    slot_index);
}

void SerpentineGateSelector::revoke_target_authority() noexcept
{
  target_has_been_presented_ = false;
  target_ready_since_s_ = 0.0;
  target_valid_until_s_ = 0.0;
}

}  // namespace racing_planning
