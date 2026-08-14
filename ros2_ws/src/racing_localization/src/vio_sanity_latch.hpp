#pragma once

class VioSanityLatch
{
public:
  bool healthy() const noexcept
  {
    return !fault_latched_;
  }

  bool latch_fault() noexcept
  {
    const bool first_fault = !fault_latched_;
    fault_latched_ = true;
    return first_fault;
  }

private:
  bool fault_latched_{false};
};
