#pragma once

#include <cmath>

enum class VioCovarianceDecision
{
  Accept,
  DropDuringInitialization,
  LatchFault,
};

inline VioCovarianceDecision vio_covariance_decision(
  double variance, double limit, bool have_accepted_sample)
{
  const bool valid =
    std::isfinite(variance) && variance > 0.0 && variance <= limit;
  if (valid) {
    return VioCovarianceDecision::Accept;
  }
  return have_accepted_sample ?
         VioCovarianceDecision::LatchFault :
         VioCovarianceDecision::DropDuringInitialization;
}
