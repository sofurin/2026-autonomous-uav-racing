#include "racing_perception_cpp/processing_rate_limiter.hpp"
#include <gtest/gtest.h>
using racing_perception_cpp::ProcessingRateLimiter;
TEST(ProcessingRateLimiter, KeepsCameraCadenceDespiteArrivalJitter) {
  ProcessingRateLimiter limiter; constexpr int64_t period=33333333;
  int count=0;
  for(int i=0;i<300;++i) count+=limiter.admit(1000000000LL+i*period+(i%2?2000000:0),period);
  EXPECT_EQ(count,300);
}
TEST(ProcessingRateLimiter, CapsOverspeedAndDoesNotCatchUpAfterPause) {
  ProcessingRateLimiter limiter; constexpr int64_t period=33333333;
  int count=0;
  for(int i=0;i<1200;++i) count+=limiter.admit(1000000000LL+i*period/4,period);
  EXPECT_GE(count,299); EXPECT_LE(count,301);
  EXPECT_TRUE(limiter.admit(20000000000LL,period));
  EXPECT_FALSE(limiter.admit(20001000000LL,period));
}
