/*
   Copyright (C) 2022 ardupilot.org

   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU Lesser General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU Lesser General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include <chrono>
#include <string>
#include <unordered_set>
#include <vector>

#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Export.hh>

namespace gz
{
namespace sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE {

/// \brief Helper function to get an entity given its unscoped name.
///
/// \param[in] _name Entity's unscoped name.
/// \param[in] _ecm Immutable reference to ECM.
/// \param[in] _relativeTo Entity that the unscoped name is relative to.
/// If not provided, the unscoped name could be relative to any entity.
/// \return All entities that match the unscoped name and relative to
/// requirements, or an empty set otherwise.
std::unordered_set<Entity> EntitiesFromUnscopedName(
    const std::string &_name, const EntityComponentManager &_ecm,
    Entity _relativeTo = kNullEntity);

/// \brief Get the ID of a joint entity which is a descendent of this model.
///
/// A replacement for gz::sim::Model::JointByName which does not resolve
/// joints for nested models.
/// \param[in] _ecm Entity-component manager.
/// \param[in] _entity Model entity.
/// \param[in] _name Scoped joint name.
/// \return Joint entity.
Entity JointByName(EntityComponentManager &_ecm,
    Entity _modelEntity,
    const std::string &_name);

/// \brief Get the name of a sensor in the rendering scene: its scoped name
/// without the world.
///
/// Safe to call from a sensor plugin's Configure: the model may not be
/// attached to the world yet then, so the world's name is removed only when
/// present. Removing the first component instead would remove the model's
/// name there.
/// \param[in] _sensor Sensor entity.
/// \param[in] _ecm Entity-component manager.
/// \return Scoped sensor name, e.g. "iris::gimbal::pitch_link::camera".
std::string RenderingSensorName(
    Entity _sensor, const EntityComponentManager &_ecm);

/// \brief Update period of a gz-sensors sensor, truncated to the clock
///        resolution as gz-sensors does.
///
/// \param[in] _rate Sensor update rate in Hz.
/// \return The update period, zero if the sensor updates every step.
std::chrono::steady_clock::duration SensorUpdatePeriod(double _rate);

/// \brief Whether a gz-sensors sensor publishes a sample at the step at
///        _simTime, given that its last sample was published at _stamp.
///
/// A gz-sensors sensor publishes at the first step at or after each
/// multiple of its update period, so a sample is due if a multiple lies in
/// (_stamp, _simTime]. gz-sensors before 8.3.0 (Harmonic), 9.3.0 (Ionic)
/// and 10.2.0 (Jetty) truncate the period to milliseconds, so this only
/// holds there for a whole number of milliseconds.
///
/// \param[in] _stamp Sim time of the last published sample.
/// \param[in] _simTime Sim time of the step.
/// \param[in] _period Update period from SensorUpdatePeriod().
/// \return True if a sample is published at _simTime.
bool SensorSampleDue(
    const std::chrono::steady_clock::duration &_stamp,
    const std::chrono::steady_clock::duration &_simTime,
    const std::chrono::steady_clock::duration &_period);

}
}  // namespace sim
}  // namespace gz
