/*
   Copyright (C) 2023 ArduPilot.org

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
#ifndef CAMERAZOOMPLUGIN_HH_
#define CAMERAZOOMPLUGIN_HH_

#include <memory>

#include <gz/sim/System.hh>

namespace gz {
namespace sim {
inline namespace GZ_SIM_VERSION_NAMESPACE {
namespace systems {

/// \brief Camera zoom plugin.
///
/// Zooms the camera it is attached to on gz.msgs.Double zoom commands.
///
/// ## System parameters
///
/// - `<max_zoom>` maximum zoom factor. Default 10.
/// - `<slew_rate>` focal length change per second, in meters. Default:
///   instant.
/// - `<topic>` zoom command topic. Defaults to one that follows the camera's
///   scoped name, e.g. a camera `camera` on link `pitch_link` of model
///   `gimbal` nested in model `alpha` listens on
///   `/model/alpha/model/gimbal/link/pitch_link/sensor/camera/zoom/cmd_zoom`.
///   Without `<topic>`, the former default
///   `/model/<model>/sensor/<sensor>/zoom/cmd_zoom` also works for now, with
///   a warning, as every camera with the same model and sensor names shares
///   it.
class CameraZoomPlugin :
    public System,
    public ISystemConfigure,
    public ISystemPreUpdate
{
  /// \brief Destructor
  public: virtual ~CameraZoomPlugin();

  /// \brief Constructor
  public: CameraZoomPlugin();

  // Documentation inherited
  public: void PreUpdate(const gz::sim::UpdateInfo &_info,
                         gz::sim::EntityComponentManager &_ecm) final;

  // Documentation inherited
  public: void Configure(const Entity &_entity,
                         const std::shared_ptr<const sdf::Element> &_sdf,
                         EntityComponentManager &_ecm,
                         EventManager &) final;

  /// \internal
  /// \brief Private implementation
  private: class Impl;
  private: std::unique_ptr<Impl> impl;
};

}  // namespace systems
}
}  // namespace sim
}  // namespace gz

#endif  // CAMERAZOOMPLUGIN_HH_
