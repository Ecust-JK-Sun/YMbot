#include "kl6e_force_sensor_pdo/lowpass.hpp"
#include <gtest/gtest.h>
#include <limits>

using namespace kl6e_pdo;

TEST(WrenchLowPass, FirstAndConstantSamplesPreserveAllSixAxes) {
  WrenchLowPass filter;
  const std::array<float,6> input{6.f,-2.f,-9.f,.03f,-.4f,.002f};
  for (int i=0;i<100;++i) {
    const auto output=filter.update(input,i*10000000LL);
    for (size_t axis=0;axis<6;++axis) EXPECT_NEAR(output[axis],input[axis],1e-12);
  }
}

TEST(WrenchLowPass, IrregularSamplingPreservesSustainedForceWithCorrectStepResponse) {
  WrenchLowPass filter;
  filter.update({},0);
  const std::array<float,6> step{12.f,-5.f,2.f,.3f,-.6f,.01f};
  constexpr double tau=6.2831853071795864769;
  for (int ms:{50,130,260,340,500,700,900,1100,1300}) {
    const auto output=filter.update(step,ms*1000000LL);
    for (size_t axis=0;axis<6;++axis)
      EXPECT_NEAR(output[axis],double(step[axis])*(1.-std::exp(-tau*ms/1000.)),1e-12);
  }
  const auto held=filter.update(step,1500000000LL);
  EXPECT_NEAR(held[0],12.,.002);  // A held force is not gradually zeroed.
}

TEST(WrenchLowPass, AlternatingNoiseIsAttenuatedWhileMeanIsRetained) {
  WrenchLowPass filter;
  std::array<float,6> input;
  input.fill(10.f); filter.update(input,0);
  double sum=0.;
  for (int i=1;i<=100;++i) {
    input.fill(i%2 ? 9.f : 11.f);
    const auto output=filter.update(input,i*100000000LL);
    if (i>20) EXPECT_LT(std::abs(output[0]-10.),.4);
    if (i>80) sum+=output[0];
  }
  EXPECT_NEAR(sum/20,10.,1e-4);
}

TEST(WrenchLowPass, LongGapsAndExplicitResetsStartFromCurrentMeasurement) {
  WrenchLowPass filter;
  std::array<float,6> input;
  input.fill(1.f); filter.update(input,1000000000LL);
  input.fill(20.f);
  const auto output=filter.update(input,2000000000LL);
  for (auto value:output) EXPECT_DOUBLE_EQ(value,20.);
  EXPECT_EQ(filter.gap_resets(),1u); EXPECT_DOUBLE_EQ(filter.alpha(),1.);
  filter.reset(); input.fill(-3.f);
  const auto restarted=filter.update(input,2010000000LL);
  for (auto value:restarted) EXPECT_DOUBLE_EQ(value,-3.);
}

TEST(WrenchLowPass, InvalidMeasurementsAndTimestampsDoNotPoisonHistory) {
  WrenchLowPass filter;
  std::array<float,6> input;
  input.fill(1.f); filter.update(input,1000000000LL);
  input[2]=std::numeric_limits<float>::quiet_NaN();
  EXPECT_THROW(filter.update(input,1100000000LL),std::invalid_argument);
  input.fill(2.f);
  EXPECT_THROW(filter.update(input,1000000000LL),std::invalid_argument);
  EXPECT_THROW(filter.update(input,900000000LL),std::invalid_argument);
  EXPECT_THROW(filter.update(input,-1),std::invalid_argument);
  const auto output=filter.update(input,1200000000LL);
  const double alpha=-std::expm1(-6.2831853071795864769*.2);
  for (auto value:output) EXPECT_NEAR(value,1.+alpha,1e-12);
}

TEST(WrenchLowPass, InvalidConfigurationsAreRejected) {
  EXPECT_THROW(WrenchLowPass(0.),std::invalid_argument);
  EXPECT_THROW(WrenchLowPass(-1.),std::invalid_argument);
  EXPECT_THROW(WrenchLowPass(std::numeric_limits<double>::quiet_NaN()),std::invalid_argument);
  EXPECT_THROW(WrenchLowPass(1.,0.),std::invalid_argument);
  EXPECT_THROW(WrenchLowPass(1.,std::numeric_limits<double>::infinity()),std::invalid_argument);
}
