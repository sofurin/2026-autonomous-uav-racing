#pragma once

#include <cmath>

enum class VioCovarianceDecision
{
  Accept,
  DropInvalidSample,
  LatchFault,
};

inline VioCovarianceDecision vio_covariance_decision(
  double variance, double limit, bool have_accepted_sample)
{
  // OpenVINS can alternate between a valid full-odometry sample and an
  // all-NaN sample while its dynamic initializer is still converging.  Such
  // samples are never safe to forward, but the healthy pose-only fallback
  // must remain available.  Staleness protection catches loss of both paths.
  if (!std::isfinite(variance) || variance <= 0.0) {
    return VioCovarianceDecision::DropInvalidSample;
  }
  if (variance <= limit) {
    return VioCovarianceDecision::Accept;
  }
  return have_accepted_sample ?
         VioCovarianceDecision::LatchFault :
         VioCovarianceDecision::DropInvalidSample;
}
