/*
    MIT License

    Copyright (c) 2021 Zhepei Wang (wangzhepei@live.com)

    Permission is hereby granted, free of charge, to any person obtaining a copy
    of this software and associated documentation files (the "Software"), to deal
    in the Software without restriction, including without limitation the rights
    to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
    copies of the Software, and to permit persons to whom the Software is
    furnished to do so, subject to the following conditions:

    The above copyright notice and this permission notice shall be included in all
    copies or substantial portions of the Software.

    THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
    IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
    FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
    AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
    LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
    OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
    SOFTWARE.
*/

#pragma once

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <type_traits>
#include <vector>

namespace racing_planning::third_party::gcopter_e0444f6
{

inline constexpr double kMinimumScaledPivotRatio =
  1.4901161193847656e-8;  // sqrt(binary64 epsilon)

// Reduced from GCOPTER's BandedSystem. The storage is RAII-owned and numerical
// breakdown is observable; the banded no-pivot LU equations are unchanged.
class BandedSystem final
{
public:
  BandedSystem() = default;
  BandedSystem(const BandedSystem &) = delete;
  BandedSystem & operator=(const BandedSystem &) = delete;
  BandedSystem(BandedSystem &&) = delete;
  BandedSystem & operator=(BandedSystem &&) = delete;

  bool create(const int n, const int lower_bandwidth, const int upper_bandwidth)
  {
    if (n <= 0 || lower_bandwidth < 0 || upper_bandwidth < 0) {
      return false;
    }
    const std::size_t row_width =
      static_cast<std::size_t>(lower_bandwidth) +
      static_cast<std::size_t>(upper_bandwidth) + 1U;
    const std::size_t count = static_cast<std::size_t>(n) * row_width;
    if (row_width == 0U || count / row_width != static_cast<std::size_t>(n)) {
      return false;
    }
    n_ = n;
    lower_bandwidth_ = lower_bandwidth;
    upper_bandwidth_ = upper_bandwidth;
    data_.assign(count, 0.0);
    return true;
  }

  void reset()
  {
    std::fill(data_.begin(), data_.end(), 0.0);
  }

  const double & operator()(const int row, const int column) const
  {
    return data_[index(row, column)];
  }

  double & operator()(const int row, const int column)
  {
    return data_[index(row, column)];
  }

  bool factorize_lu()
  {
    for (int pivot_index = 0; pivot_index <= n_ - 2; ++pivot_index) {
      const int last_row = std::min(
        pivot_index + lower_bandwidth_, n_ - 1);
      const int last_column = std::min(
        pivot_index + upper_bandwidth_, n_ - 1);
      const double pivot = operator()(pivot_index, pivot_index);
      double active_row_scale = 0.0;
      for (int column = pivot_index; column <= last_column; ++column) {
        const double value = std::abs(operator()(pivot_index, column));
        if (!std::isfinite(value)) {
          return false;
        }
        active_row_scale = std::max(active_row_scale, value);
      }
      // A no-pivot factorization cannot recover a trustworthy coefficient
      // solution once an active pivot loses roughly half the binary64 digits.
      // This is a candidate-quality gate, not a condition-number proof.
      if (!std::isfinite(pivot) || active_row_scale == 0.0 ||
        std::abs(pivot) <= kMinimumScaledPivotRatio * active_row_scale)
      {
        return false;
      }
      for (int row = pivot_index + 1; row <= last_row; ++row) {
        if (operator()(row, pivot_index) != 0.0) {
          operator()(row, pivot_index) /= pivot;
          if (!std::isfinite(operator()(row, pivot_index))) {
            return false;
          }
        }
      }
      for (int column = pivot_index + 1; column <= last_column; ++column) {
        const double upper_value = operator()(pivot_index, column);
        if (upper_value != 0.0) {
          for (int row = pivot_index + 1; row <= last_row; ++row) {
            if (operator()(row, pivot_index) != 0.0) {
              operator()(row, column) -=
                operator()(row, pivot_index) * upper_value;
              if (!std::isfinite(operator()(row, column))) {
                return false;
              }
            }
          }
        }
      }
    }
    const double final_pivot = operator()(n_ - 1, n_ - 1);
    return std::isfinite(final_pivot) && final_pivot != 0.0;
  }

  template<typename EigenMatrix>
  bool solve(EigenMatrix & right_hand_side) const
  {
    for (int column = 0; column <= n_ - 1; ++column) {
      const int last_row = std::min(
        column + lower_bandwidth_, n_ - 1);
      for (int row = column + 1; row <= last_row; ++row) {
        if (operator()(row, column) != 0.0) {
          right_hand_side.row(row) -=
            operator()(row, column) * right_hand_side.row(column);
        }
      }
    }
    for (int column = n_ - 1; column >= 0; --column) {
      const double pivot = operator()(column, column);
      if (!std::isfinite(pivot) || pivot == 0.0) {
        return false;
      }
      right_hand_side.row(column) /= pivot;
      const int first_row = std::max(0, column - upper_bandwidth_);
      for (int row = first_row; row <= column - 1; ++row) {
        if (operator()(row, column) != 0.0) {
          right_hand_side.row(row) -=
            operator()(row, column) * right_hand_side.row(column);
        }
      }
    }
    return right_hand_side.allFinite();
  }

private:
  std::size_t index(const int row, const int column) const
  {
    const int band_row = row - column + upper_bandwidth_;
    return static_cast<std::size_t>(band_row) *
           static_cast<std::size_t>(n_) +
           static_cast<std::size_t>(column);
  }

  int n_{0};
  int lower_bandwidth_{0};
  int upper_bandwidth_{0};
  std::vector<double> data_{};
};

// Fixed-version, reduced MINCO s=3 non-uniform-time coefficient solver. Only
// the boundary/interior constraint solve used by this project is retained.
class MincoS3Nu final
{
public:
  MincoS3Nu() = default;
  MincoS3Nu(const MincoS3Nu &) = delete;
  MincoS3Nu & operator=(const MincoS3Nu &) = delete;
  MincoS3Nu(MincoS3Nu &&) = delete;
  MincoS3Nu & operator=(MincoS3Nu &&) = delete;

  bool set_conditions(
    const Eigen::Matrix3d & head_state,
    const Eigen::Matrix3d & tail_state,
    const int piece_count)
  {
    if (piece_count <= 0 || piece_count > std::numeric_limits<int>::max() / 6 ||
      !head_state.allFinite() || !tail_state.allFinite() ||
      !system_.create(6 * piece_count, 6, 6))
    {
      return false;
    }
    piece_count_ = piece_count;
    head_pva_ = head_state;
    tail_pva_ = tail_state;
    coefficients_.resize(6 * piece_count_, 3);
    durations_.resize(piece_count_);
    duration_squared_.resize(piece_count_);
    duration_cubed_.resize(piece_count_);
    duration_fourth_.resize(piece_count_);
    duration_fifth_.resize(piece_count_);
    configured_ = true;
    return true;
  }

  bool set_parameters(
    const Eigen::Matrix3Xd & interior_positions,
    const Eigen::VectorXd & durations)
  {
    if (!configured_ || interior_positions.rows() != 3 ||
      interior_positions.cols() != piece_count_ - 1 ||
      durations.size() != piece_count_ ||
      !interior_positions.allFinite() || !durations.allFinite() ||
      (durations.array() <= 0.0).any())
    {
      return false;
    }

    durations_ = durations;
    duration_squared_ = durations_.cwiseProduct(durations_);
    duration_cubed_ = duration_squared_.cwiseProduct(durations_);
    duration_fourth_ = duration_squared_.cwiseProduct(duration_squared_);
    duration_fifth_ = duration_fourth_.cwiseProduct(durations_);
    if (!duration_squared_.allFinite() || !duration_cubed_.allFinite() ||
      !duration_fourth_.allFinite() || !duration_fifth_.allFinite())
    {
      return false;
    }

    system_.reset();
    coefficients_.setZero();

    system_(0, 0) = 1.0;
    system_(1, 1) = 1.0;
    system_(2, 2) = 2.0;
    coefficients_.row(0) = head_pva_.col(0).transpose();
    coefficients_.row(1) = head_pva_.col(1).transpose();
    coefficients_.row(2) = head_pva_.col(2).transpose();

    for (int piece = 0; piece < piece_count_ - 1; ++piece) {
      const int row = 6 * piece;
      system_(row + 3, row + 3) = 6.0;
      system_(row + 3, row + 4) = 24.0 * durations_(piece);
      system_(row + 3, row + 5) = 60.0 * duration_squared_(piece);
      system_(row + 3, row + 9) = -6.0;
      system_(row + 4, row + 4) = 24.0;
      system_(row + 4, row + 5) = 120.0 * durations_(piece);
      system_(row + 4, row + 10) = -24.0;

      system_(row + 5, row) = 1.0;
      system_(row + 5, row + 1) = durations_(piece);
      system_(row + 5, row + 2) = duration_squared_(piece);
      system_(row + 5, row + 3) = duration_cubed_(piece);
      system_(row + 5, row + 4) = duration_fourth_(piece);
      system_(row + 5, row + 5) = duration_fifth_(piece);

      system_(row + 6, row) = 1.0;
      system_(row + 6, row + 1) = durations_(piece);
      system_(row + 6, row + 2) = duration_squared_(piece);
      system_(row + 6, row + 3) = duration_cubed_(piece);
      system_(row + 6, row + 4) = duration_fourth_(piece);
      system_(row + 6, row + 5) = duration_fifth_(piece);
      system_(row + 6, row + 6) = -1.0;

      system_(row + 7, row + 1) = 1.0;
      system_(row + 7, row + 2) = 2.0 * durations_(piece);
      system_(row + 7, row + 3) = 3.0 * duration_squared_(piece);
      system_(row + 7, row + 4) = 4.0 * duration_cubed_(piece);
      system_(row + 7, row + 5) = 5.0 * duration_fourth_(piece);
      system_(row + 7, row + 7) = -1.0;

      system_(row + 8, row + 2) = 2.0;
      system_(row + 8, row + 3) = 6.0 * durations_(piece);
      system_(row + 8, row + 4) = 12.0 * duration_squared_(piece);
      system_(row + 8, row + 5) = 20.0 * duration_cubed_(piece);
      system_(row + 8, row + 8) = -2.0;

      coefficients_.row(row + 5) =
        interior_positions.col(piece).transpose();
    }

    const int final_row = 6 * piece_count_;
    const int final_piece = piece_count_ - 1;
    system_(final_row - 3, final_row - 6) = 1.0;
    system_(final_row - 3, final_row - 5) = durations_(final_piece);
    system_(final_row - 3, final_row - 4) = duration_squared_(final_piece);
    system_(final_row - 3, final_row - 3) = duration_cubed_(final_piece);
    system_(final_row - 3, final_row - 2) = duration_fourth_(final_piece);
    system_(final_row - 3, final_row - 1) = duration_fifth_(final_piece);
    system_(final_row - 2, final_row - 5) = 1.0;
    system_(final_row - 2, final_row - 4) = 2.0 * durations_(final_piece);
    system_(final_row - 2, final_row - 3) = 3.0 * duration_squared_(final_piece);
    system_(final_row - 2, final_row - 2) = 4.0 * duration_cubed_(final_piece);
    system_(final_row - 2, final_row - 1) = 5.0 * duration_fourth_(final_piece);
    system_(final_row - 1, final_row - 4) = 2.0;
    system_(final_row - 1, final_row - 3) = 6.0 * durations_(final_piece);
    system_(final_row - 1, final_row - 2) = 12.0 * duration_squared_(final_piece);
    system_(final_row - 1, final_row - 1) = 20.0 * duration_cubed_(final_piece);

    coefficients_.row(final_row - 3) = tail_pva_.col(0).transpose();
    coefficients_.row(final_row - 2) = tail_pva_.col(1).transpose();
    coefficients_.row(final_row - 1) = tail_pva_.col(2).transpose();

    return system_.factorize_lu() && system_.solve(coefficients_) &&
           coefficients_.allFinite();
  }

  const Eigen::MatrixX3d & coefficients() const noexcept
  {
    return coefficients_;
  }

private:
  int piece_count_{0};
  bool configured_{false};
  Eigen::Matrix3d head_pva_{};
  Eigen::Matrix3d tail_pva_{};
  BandedSystem system_{};
  Eigen::MatrixX3d coefficients_{};
  Eigen::VectorXd durations_{};
  Eigen::VectorXd duration_squared_{};
  Eigen::VectorXd duration_cubed_{};
  Eigen::VectorXd duration_fourth_{};
  Eigen::VectorXd duration_fifth_{};
};

static_assert(!std::is_copy_constructible_v<BandedSystem>);
static_assert(!std::is_move_constructible_v<BandedSystem>);
static_assert(!std::is_copy_constructible_v<MincoS3Nu>);
static_assert(!std::is_move_constructible_v<MincoS3Nu>);

}  // namespace racing_planning::third_party::gcopter_e0444f6
