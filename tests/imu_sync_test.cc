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

#include <rapidjson/document.h>

#include <gz/msgs/imu.pb.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <utility>

#include <gz/common/Console.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/Utility.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/transport/Node.hh>

#include "ArduPilotPlugin.hh"
#include "SocketUDP.hh"

namespace
{
/// \brief A world with a free floating body spun by a constant torque, so
///        the IMU reading changes at every step, and the ArduPilot plugin in
///        lock-step on _port.
std::string WorldSdf(double _imuRate, uint16_t _port)
{
  std::ostringstream sdf;
  sdf << R"(<?xml version="1.0"?>
<sdf version="1.9">
  <world name="imu_sync">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system"
        name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <model name="body">
      <pose>0 0 10 0 0 0</pose>
      <link name="base_link">
        <inertial>
          <mass>1</mass>
          <inertia>
            <ixx>0.01</ixx><iyy>0.02</iyy><izz>0.03</izz>
          </inertia>
        </inertial>
        <sensor name="imu_sensor" type="imu">
          <always_on>1</always_on>
          <update_rate>)" << _imuRate << R"(</update_rate>
        </sensor>
      </link>
      <plugin filename="ArduPilotPlugin" name="ArduPilotPlugin">
        <fdm_addr>127.0.0.1</fdm_addr>
        <fdm_port_in>)" << _port << R"(</fdm_port_in>
        <lock_step>1</lock_step>
        <imuName>imu_sensor</imuName>
      </plugin>
    </model>
  </world>
</sdf>)";
  return sdf.str();
}

/// \brief What a lock-step run produced.
struct SitlRun
{
  /// \brief JSON state packets, by their timestamp in ns.
  std::map<int64_t, std::string> json;

  /// \brief IMU samples published by the sensor, by their stamp in ns.
  std::map<int64_t, gz::msgs::IMU> imu;

  /// \brief What the server logged to stderr.
  std::string log;
};

int64_t ToNs(double _seconds)
{
  return std::llround(_seconds * 1e9);
}

/// \brief Run the world for _iterations steps with a fake ArduPilot SITL that
///        sends a servo packet each time it receives a state packet.
SitlRun RunSitl(double _imuRate, uint16_t _port, int _iterations)
{
  SitlRun run;

  // ctest runs each test case in its own process, maybe in parallel: keep
  // their topics apart
  setenv("GZ_PARTITION",
         ("imu_sync_test_" + std::to_string(getpid())).c_str(), 1);

  // capture the warnings, which gz-common writes to stderr
  gz::common::Console::SetVerbosity(2);
  std::FILE *log = std::tmpfile();
  std::fflush(stderr);
  const int stderrFd = dup(STDERR_FILENO);
  dup2(fileno(log), STDERR_FILENO);

  gz::sim::ServerConfig config;
  config.SetSdfString(WorldSdf(_imuRate, _port));
  gz::sim::TestFixture fixture(config);
  gz::sim::Entity link{gz::sim::kNullEntity};
  fixture.OnPreUpdate(
      [&](const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &_ecm)
      {
        if (link == gz::sim::kNullEntity)
        {
          link = _ecm.EntityByComponents(
              gz::sim::components::Name("base_link"),
              gz::sim::components::Link());
        }
        gz::sim::Link(link).AddWorldWrench(_ecm,
            gz::math::Vector3d::Zero, gz::math::Vector3d(0.01, 0.02, 0.03));
      }).Finalize();

  const std::string imuTopic =
      "/world/imu_sync/model/body/link/base_link/sensor/imu_sensor/imu";
  std::mutex imuMutex;
  gz::transport::Node node;
  node.Subscribe(imuTopic,
      std::function<void(const gz::msgs::IMU &)>(
          [&](const gz::msgs::IMU &_msg)
          {
            std::lock_guard<std::mutex> lock(imuMutex);
            run.imu[ToNs(std::chrono::duration<double>(
                gz::msgs::Convert(_msg.header().stamp())).count())] = _msg;
          }));

  std::atomic<bool> done{false};
  std::thread sitl([&]()
  {
    SocketUDP sock(false, true);
    gz::sim::systems::servo_packet_16 pkt{};
    pkt.magic = 18458;
    pkt.frame_rate = 1000;
    char buf[4096];
    while (!done)
    {
      ++pkt.frame_count;
      sock.sendto(&pkt, sizeof(pkt), "127.0.0.1", _port);
      const ssize_t size = sock.recv(buf, sizeof(buf) - 1, 100);
      if (size <= 0)
      {
        continue;
      }
      buf[size] = '\0';
      rapidjson::Document doc;
      doc.Parse(buf);
      if (!doc.HasParseError() && doc.HasMember("timestamp"))
      {
        run.json[ToNs(doc["timestamp"].GetDouble())] = buf;
      }
    }
  });

  fixture.Server()->Run(true, _iterations, false);
  done = true;
  sitl.join();
  node.Unsubscribe(imuTopic);

  std::fflush(stderr);
  dup2(stderrFd, STDERR_FILENO);
  close(stderrFd);
  std::rewind(log);
  for (int c; (c = std::fgetc(log)) != EOF;)
  {
    run.log += static_cast<char>(c);
  }
  std::fclose(log);
  std::fputs(run.log.c_str(), stderr);

  std::lock_guard<std::mutex> lock(imuMutex);
  return run;
}

/// \brief Return the gyro and accel of a state packet.
std::pair<gz::math::Vector3d, gz::math::Vector3d> JsonImu(
    const std::string &_json)
{
  rapidjson::Document doc;
  doc.Parse(_json.c_str());
  const auto &gyro = doc["imu"]["gyro"];
  const auto &accel = doc["imu"]["accel_body"];
  return {
    {gyro[0].GetDouble(), gyro[1].GetDouble(), gyro[2].GetDouble()},
    {accel[0].GetDouble(), accel[1].GetDouble(), accel[2].GetDouble()}};
}
}  // namespace

/// IMU update rate in Hz, with 1 ms physics steps.
class ImuSync : public ::testing::TestWithParam<double>
{
};

// Each state packet must carry the IMU sample of its own step, or the latest
// sample when the IMU does not publish at that step.
TEST_P(ImuSync, StateUsesImuSampleOfItsStep)
{
  const double rate = GetParam();
  const auto run = RunSitl(rate, static_cast<uint16_t>(19000 + rate), 1000);

  ASSERT_GT(run.json.size(), 500u);
  ASSERT_GT(run.imu.size(), 1u);
  // the test is only meaningful if the IMU reading changes
  ASSERT_NE(run.imu.begin()->second.angular_velocity().x(),
            run.imu.rbegin()->second.angular_velocity().x());

  int mismatches = 0;
  std::string first;
  for (const auto &[stamp, json] : run.json)
  {
    auto sample = run.imu.upper_bound(stamp);
    ASSERT_NE(sample, run.imu.begin()) << "no IMU sample before " << stamp;
    --sample;
    const auto [gyro, accel] = JsonImu(json);
    const auto &msg = sample->second;
    if (gyro != gz::math::Vector3d(msg.angular_velocity().x(),
            msg.angular_velocity().y(), msg.angular_velocity().z()) ||
        accel != gz::math::Vector3d(msg.linear_acceleration().x(),
            msg.linear_acceleration().y(), msg.linear_acceleration().z()))
    {
      if (mismatches++ == 0)
      {
        first = "state at " + std::to_string(stamp) + " ns does not carry"
            " the IMU sample stamped " + std::to_string(sample->first) + " ns";
      }
    }
  }
  EXPECT_EQ(mismatches, 0) << "out of " << run.json.size() << ", first: "
                           << first;

  // waiting for the IMU must not time out
  EXPECT_EQ(run.log.find("not received"), std::string::npos);
}

INSTANTIATE_TEST_SUITE_P(Rates, ImuSync,
    ::testing::Values(250.0, 1000.0, 2000.0),
    [](const ::testing::TestParamInfo<double> &_info)
    {
      return std::to_string(static_cast<int>(_info.param)) + "Hz";
    });

// Two runs must send the same state for the same sim time.
TEST(ImuSync, Reproducible)
{
  const auto a = RunSitl(1000.0, 19100, 1000);
  const auto b = RunSitl(1000.0, 19101, 1000);

  int common = 0;
  int different = 0;
  for (const auto &[stamp, json] : a.json)
  {
    const auto other = b.json.find(stamp);
    if (other == b.json.end())
    {
      continue;
    }
    ++common;
    different += json != other->second;
  }
  ASSERT_GT(common, 500);
  EXPECT_EQ(different, 0) << "out of " << common << " common states";
}
