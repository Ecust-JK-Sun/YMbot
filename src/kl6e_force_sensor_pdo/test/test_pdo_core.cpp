#include "kl6e_force_sensor_pdo/pdo_core.hpp"
#include <gtest/gtest.h>
#include <limits>
#include <thread>

using namespace kl6e_pdo;

TEST(PdoCore, CommunicationAndFiniteValuesAreBothRequired) {
  std::array<float,6> values{1.f,-2.f,3.f,.1f,-.2f,.3f};
  EXPECT_TRUE(valid_measurement(true,true,values));
  EXPECT_FALSE(valid_measurement(false,true,values));
  EXPECT_FALSE(valid_measurement(true,false,values));
  values[3]=std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(valid_measurement(true,true,values));
  values[3]=std::numeric_limits<float>::infinity();
  EXPECT_FALSE(valid_measurement(true,true,values));
}

TEST(PdoCore, PublicationRateCannotExceedBusRateOrUseInvalidOptions) {
  Options options;
  EXPECT_NO_THROW(options.validate());
  options.rate_hz=100.; EXPECT_THROW(options.validate(),std::invalid_argument);
  options.cycle_us=1000; EXPECT_NO_THROW(options.validate());
  options.rate_hz=1001.; EXPECT_THROW(options.validate(),std::invalid_argument);
  options.rate_hz=0.; EXPECT_THROW(options.validate(),std::invalid_argument);
  options.rate_hz=std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(options.validate(),std::invalid_argument);
  options=Options{}; options.cycle_us=0; EXPECT_THROW(options.validate(),std::invalid_argument);
  options=Options{}; options.position=-1; EXPECT_THROW(options.validate(),std::invalid_argument);
  options=Options{}; options.dc_assign=65536; EXPECT_THROW(options.validate(),std::invalid_argument);
  options=Options{}; options.rt_priority=50; options.cpu=0; options.lock_memory=1;
  EXPECT_NO_THROW(options.validate());
  options.rt_priority=100; EXPECT_THROW(options.validate(),std::invalid_argument);
  options=Options{}; options.cpu=-2; EXPECT_THROW(options.validate(),std::invalid_argument);
  options=Options{}; options.cpu=1024; EXPECT_THROW(options.validate(),std::invalid_argument);
  options=Options{}; options.lock_memory=2; EXPECT_THROW(options.validate(),std::invalid_argument);
}

TEST(PdoCore, FullQueueRejectsNewDataWithoutOverwritingUnreadData) {
  Queue<4> queue;
  Sample sample, result;
  for (int i=1;i<=3;++i) { sample.stamp_ns=i; ASSERT_TRUE(queue.push(sample)); }
  sample.stamp_ns=4;
  EXPECT_FALSE(queue.push(sample));
  ASSERT_TRUE(queue.pop(result)); EXPECT_EQ(result.stamp_ns,1);
  ASSERT_TRUE(queue.push(sample));
  for (int i=2;i<=4;++i) { ASSERT_TRUE(queue.pop(result)); EXPECT_EQ(result.stamp_ns,i); }
  EXPECT_FALSE(queue.pop(result));
}

TEST(PdoCore, ProducerAndConsumerRetainOrderAcrossConcurrentWraps) {
  Queue<128> queue;
  constexpr int count=100000;
  std::thread producer([&] {
    for (int i=1;i<=count;++i) {
      Sample sample; sample.stamp_ns=i; sample.values[0]=static_cast<float>(i);
      while (!queue.push(sample)) std::this_thread::yield();
    }
  });
  for (int i=1;i<=count;++i) {
    Sample result;
    while (!queue.pop(result)) std::this_thread::yield();
    EXPECT_EQ(result.stamp_ns,i); EXPECT_FLOAT_EQ(result.values[0],static_cast<float>(i));
  }
  producer.join();
}
