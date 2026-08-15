#include "vio_covariance_gate.hpp"

#include <cassert>
#include <limits>

int main()
{
  using Decision = VioCovarianceDecision;

  assert(vio_covariance_decision(0.10, 0.25, false) == Decision::Accept);
  assert(
    vio_covariance_decision(
      std::numeric_limits<double>::quiet_NaN(), 0.25, false) ==
    Decision::DropInvalidSample);
  assert(
    vio_covariance_decision(0.0, 0.25, false) ==
    Decision::DropInvalidSample);
  assert(
    vio_covariance_decision(0.30, 0.25, false) ==
    Decision::DropInvalidSample);

  assert(
    vio_covariance_decision(
      std::numeric_limits<double>::quiet_NaN(), 0.25, true) ==
    Decision::DropInvalidSample);
  assert(
    vio_covariance_decision(0.0, 0.25, true) ==
    Decision::DropInvalidSample);
  assert(
    vio_covariance_decision(0.30, 0.25, true) == Decision::LatchFault);
  return 0;
}
