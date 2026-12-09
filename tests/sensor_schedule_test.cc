/*
   Copyright (C) 2026 ardupilot.org

   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU Lesser General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU Lesser General Public License for more details.

   You should have received a copy of the GNU Lesser General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
*/

#include <gtest/gtest.h>

#include <chrono>
#include <optional>
#include <string>
#include <tuple>

#include <gz/sensors/ImuSensor.hh>
#include <gz/sensors/config.hh>
#include <sdf/Imu.hh>
#include <sdf/Sensor.hh>

#include "Util.hh"

using std::chrono::steady_clock;

namespace
{
// gz-sensors before these releases truncate the update period to
// milliseconds, see SensorSampleDue()
constexpr bool kSubMillisecondSchedule =
    GZ_SENSORS_MAJOR_VERSION > 10 ||
    (GZ_SENSORS_MAJOR_VERSION == 10 && GZ_SENSORS_MINOR_VERSION >= 2) ||
    (GZ_SENSORS_MAJOR_VERSION == 9 && GZ_SENSORS_MINOR_VERSION >= 3) ||
    (GZ_SENSORS_MAJOR_VERSION == 8 && GZ_SENSORS_MINOR_VERSION >= 3);
}  // namespace

/// IMU update rate in Hz and physics step in microseconds.
class SensorSchedule
    : public ::testing::TestWithParam<std::tuple<double, int>>
{
};

// Step a gz-sensors IMU and check that SensorSampleDue() predicts each step
// at which it publishes.
TEST_P(SensorSchedule, PredictsImuSamples)
{
  const double rate = std::get<0>(GetParam());
  const steady_clock::duration step =
      std::chrono::microseconds(std::get<1>(GetParam()));
  const auto period = gz::sim::SensorUpdatePeriod(rate);
  if (!kSubMillisecondSchedule &&
      period % std::chrono::milliseconds(1) != steady_clock::duration::zero())
  {
    GTEST_SKIP() << "gz-sensors " << GZ_SENSORS_VERSION_FULL
                 << " truncates the update period to milliseconds";
  }

  sdf::Sensor sdfSensor;
  sdfSensor.SetName("imu");
  sdfSensor.SetType(sdf::SensorType::IMU);
  sdfSensor.SetUpdateRate(rate);
  sdfSensor.SetImuSensor(sdf::Imu());

  gz::sensors::ImuSensor sensor;
  ASSERT_TRUE(sensor.Load(sdfSensor));

  std::optional<steady_clock::duration> stamp;
  int samples = 0;
  for (int k = 1; k <= 2000; ++k)
  {
    const steady_clock::duration simTime = k * step;
    const bool published = sensor.Update(simTime, false);
    if (stamp)
    {
      ASSERT_EQ(published,
          gz::sim::SensorSampleDue(*stamp, simTime, period))
          << "at sim time "
          << std::chrono::duration<double>(simTime).count() << " s";
    }
    if (published)
    {
      stamp = simTime;
      ++samples;
    }
  }
  EXPECT_GT(samples, 0);
}

INSTANTIATE_TEST_SUITE_P(Rates, SensorSchedule,
    ::testing::Combine(
        ::testing::Values(100.0, 250.0, 300.0, 333.0, 400.0, 1000.0, 2000.0,
            4000.0),
        ::testing::Values(1000, 2500, 4000)),
    [](const ::testing::TestParamInfo<SensorSchedule::ParamType> &_info)
    {
      return std::to_string(static_cast<int>(std::get<0>(_info.param))) +
          "Hz_" + std::to_string(std::get<1>(_info.param)) + "us";
    });

// A zero or negative rate means the sensor updates at every step.
TEST(SensorSchedule, ZeroRateUpdatesEveryStep)
{
  EXPECT_EQ(gz::sim::SensorUpdatePeriod(0.0), steady_clock::duration::zero());
  EXPECT_EQ(gz::sim::SensorUpdatePeriod(-1.0), steady_clock::duration::zero());
  EXPECT_TRUE(gz::sim::SensorSampleDue(std::chrono::milliseconds(1),
      std::chrono::milliseconds(2), steady_clock::duration::zero()));
}
