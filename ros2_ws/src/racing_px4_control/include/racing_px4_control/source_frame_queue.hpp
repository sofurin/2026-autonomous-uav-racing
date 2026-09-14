#pragma once
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <utility>
#include <vector>

namespace racing_px4_control {
// Bounded receipt-time wait for a source-time pose bracket. Never extrapolate
// a pose or replace the image timestamp with the later processing timestamp.
template<class T> class SourceFrameQueue {
public:
  struct Frame { double source,received; T payload; bool waited{false}; };
  struct Counters {
    std::uint32_t accepted{},delivered{},expired{},invalidated{},rejected{},deferred{},recovered{};
  };
  bool push(double source,double received,std::uint32_t epoch,std::uint64_t generation,T payload) {
    synchronize(received,epoch,generation);
    if(!std::isfinite(source) || !std::isfinite(received) || source>received ||
       received-source>.15 || source<=last_source_) { ++counters_.rejected;return false; }
    last_source_=source;
    if(pending_.size()>=8) {pending_.pop_front();++counters_.expired;}
    pending_.push_back({source,received,std::move(payload)});++counters_.accepted;
    return true;
  }
  template<class Ready> std::vector<Frame> take_ready(
      double now,std::uint32_t epoch,std::uint64_t generation,Ready ready) {
    synchronize(now,epoch,generation);
    std::vector<Frame> result;
    while(!pending_.empty()) {
      auto& frame=pending_.front();
      if(!std::isfinite(now) || now<frame.received || now-frame.received>.040+1e-9 ||
          now-frame.source>.15) {
        pending_.pop_front();++counters_.expired;continue;
      }
      if(!ready(frame.source)) {
        if(!frame.waited) {frame.waited=true;++counters_.deferred;}
        break;
      }
      if(frame.waited) ++counters_.recovered;
      result.push_back(std::move(pending_.front()));pending_.pop_front();++counters_.delivered;
    }
    return result;
  }
  std::size_t pending() const {return pending_.size();}
  const Counters& counters() const {return counters_;}
private:
  void synchronize(double now,std::uint32_t epoch,std::uint64_t generation) {
    if(epoch!=epoch_ || generation!=generation_ || !std::isfinite(now) || now<last_now_) {
      counters_.invalidated+=static_cast<std::uint32_t>(pending_.size());pending_.clear();
      last_source_=-std::numeric_limits<double>::infinity();
    }
    epoch_=epoch;generation_=generation;last_now_=now;
  }
  std::deque<Frame> pending_;
  Counters counters_;
  std::uint32_t epoch_{};
  std::uint64_t generation_{};
  double last_source_{-std::numeric_limits<double>::infinity()};
  double last_now_{-std::numeric_limits<double>::infinity()};
};
}
