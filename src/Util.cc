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

#include "Util.hh"

#include <algorithm>
#include <chrono>
#include <string>
#include <unordered_set>
#include <vector>

#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/Util.hh>

namespace gz
{
namespace sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE {

//////////////////////////////////////////////////
std::unordered_set<Entity> EntitiesFromUnscopedName(
    const std::string &_name, const EntityComponentManager &_ecm,
    Entity _relativeTo)
{
  // holds entities that match
  std::vector<Entity> entities;

  if (_relativeTo == kNullEntity)
  {
    // search everything
    entities = _ecm.EntitiesByComponents(components::Name(_name));
  }
  else
  {
    // search all descendents
    auto descendents = _ecm.Descendants(_relativeTo);
    for (const auto& descendent : descendents)
    {
      if (_ecm.EntityHasComponentType(descendent,
          gz::sim::components::Name::typeId))
      {
        auto nameComp = _ecm.Component<gz::sim::components::Name>(descendent);
        if (nameComp->Data() == _name)
        {
          entities.push_back(descendent);
        }
      }
    }

  }
  if (entities.empty())
    return {};

  return std::unordered_set<Entity>(entities.begin(), entities.end());
}

//////////////////////////////////////////////////
Entity JointByName(EntityComponentManager &_ecm,
    Entity _modelEntity,
    const std::string &_name)
{
  // Retrieve entities from a scoped name.
  // See for example:
  //  https://github.com/gazebosim/ign-gazebo/pull/955
  // which applies to the LiftDrag plugin
  auto entities = entitiesFromScopedName(_name, _ecm, _modelEntity);

  if (entities.empty())
  {
    gzerr << "Joint with name [" << _name << "] not found. "
          << "The joint will not respond to ArduPilot commands\n";
    return kNullEntity;
  }
  else if (entities.size() > 1)
  {
    gzwarn << "Multiple joint entities with name[" << _name << "] found. "
            << "Using the first one.\n";
  }

  Entity joint = *entities.begin();

  // Validate
  if (!_ecm.EntityHasComponentType(joint,
      components::Joint::typeId))
  {
    gzerr << "Entity with name[" << _name << "] is not a joint\n";
    return kNullEntity;
  }

  // Ensure the joint has a velocity component
  if (!_ecm.EntityHasComponentType(joint,
      components::JointVelocity::typeId))
  {
    _ecm.CreateComponent(joint,
        components::JointVelocity());
  }

  return joint;
};

//////////////////////////////////////////////////
std::string RenderingSensorName(
    Entity _sensor, const EntityComponentManager &_ecm)
{
  std::string name = scopedName(_sensor, _ecm, "::", false);
  if (auto worldName = _ecm.Component<components::Name>(worldEntity(_ecm)))
  {
    const std::string worldPrefix = worldName->Data() + "::";
    if (name.rfind(worldPrefix, 0) == 0)
    {
      name.erase(0, worldPrefix.size());
    }
  }
  return name;
}

//////////////////////////////////////////////////
std::chrono::steady_clock::duration SensorUpdatePeriod(double _rate)
{
  using std::chrono::steady_clock;
  if (_rate <= 0.0)
  {
    return steady_clock::duration::zero();
  }
  const auto period = std::chrono::duration_cast<steady_clock::duration>(
      std::chrono::duration<double>(1.0 / _rate));
  // gz-sensors clamps rates finer than the clock resolution to one tick
  return std::max(period, steady_clock::duration{1});
}

//////////////////////////////////////////////////
bool SensorSampleDue(
    const std::chrono::steady_clock::duration &_stamp,
    const std::chrono::steady_clock::duration &_simTime,
    const std::chrono::steady_clock::duration &_period)
{
  if (_period <= std::chrono::steady_clock::duration::zero())
  {
    return true;
  }
  return _simTime / _period != _stamp / _period;
}

}
}  // namespace sim
}  // namespace gz
