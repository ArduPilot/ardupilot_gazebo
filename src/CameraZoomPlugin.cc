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

#include "CameraZoomPlugin.hh"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <gz/common/Profiler.hh>

#include <gz/math/Angle.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>

#include <gz/plugin/Register.hh>

#include <gz/math/Matrix4.hh>
#include <gz/rendering/Camera.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>

#include <gz/sim/components/BoundingBoxCamera.hh>
#include <gz/sim/components/Camera.hh>
#include <gz/sim/components/DepthCamera.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/RgbdCamera.hh>
#include <gz/sim/components/SegmentationCamera.hh>
#include <gz/sim/components/Sensor.hh>
#include <gz/sim/components/ThermalCamera.hh>
#include <gz/sim/components/World.hh>
#include <gz/sim/rendering/Events.hh>
#include "gz/sim/Events.hh"
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
/// \todo(srmainwaring) use when gz-sim7 v7.5 is released.
// #include <gz/sim/Sensor.hh>
#include <gz/sim/World.hh>
#include <gz/sim/Util.hh>

#include <gz/transport/Node.hh>

#include "Util.hh"

#include <sdf/Camera.hh>
#include <sdf/Sensor.hh>

namespace gz {
namespace sim {
inline namespace GZ_SIM_VERSION_NAMESPACE {
namespace systems {

namespace
{
//////////////////////////////////////////////////
/// \brief The SDF of a sensor held in a camera component of type
///        ComponentT, if the entity has one.
/// \param[out] _typeId The component type, set when found.
template <typename ComponentT>
sdf::Sensor *SensorSdf(
    EntityComponentManager &_ecm, Entity _entity, ComponentTypeId &_typeId)
{
  auto *comp = _ecm.Component<ComponentT>(_entity);
  if (!comp)
  {
    return nullptr;
  }
  _typeId = ComponentT::typeId;
  return &comp->Data();
}

//////////////////////////////////////////////////
/// \brief Perspective projection matrix for a horizontal field of view,
///        in the OpenGL convention gz-rendering uses.
math::Matrix4d PerspectiveProjection(
    double _hfov, double _aspectRatio, double _near, double _far)
{
  const double scale = 1.0 / std::tan(_hfov / 2.0);
  const double invDepth = 1.0 / (_far - _near);
  return math::Matrix4d(
      scale, 0.0, 0.0, 0.0,
      0.0, scale * _aspectRatio, 0.0, 0.0,
      0.0, 0.0, -(_far + _near) * invDepth, -2.0 * _far * _near * invDepth,
      0.0, 0.0, -1.0, 0.0);
}

//////////////////////////////////////////////////
/// \brief Default zoom command topic of a camera, from its scoped name
///        "<model>[::<nested model>...]::<link>::<sensor>", e.g.
///        /model/alpha/model/gimbal/link/pitch_link/sensor/camera/zoom/cmd_zoom
std::string ScopedZoomTopic(const std::string &_cameraName)
{
  std::vector<std::string> parts;
  for (size_t start = 0;;)
  {
    const size_t end = _cameraName.find("::", start);
    parts.push_back(_cameraName.substr(start, end - start));
    if (end == std::string::npos)
    {
      break;
    }
    start = end + 2;
  }
  if (parts.size() < 3)
  {
    return "";
  }
  std::string topic;
  for (size_t i = 0; i + 2 < parts.size(); ++i)
  {
    topic += "/model/" + parts[i];
  }
  return topic + "/link/" + parts[parts.size() - 2] +
      "/sensor/" + parts.back() + "/zoom/cmd_zoom";
}
}  // namespace

//////////////////////////////////////////////////
class CameraZoomPlugin::Impl
{
  /// \brief Handle a zoom command.
  public: void OnZoom(const msgs::Double &_msg);

  /// \brief Handle a zoom command on the deprecated topic: warn once, then
  ///        handle it as any other.
  public: void OnDeprecatedZoom(const msgs::Double &_msg);

  /// \brief Initialise the rendering camera.
  public: void InitialiseCamera();

  /// \todo(srmainwaring) replace with `gz::sim::Sensor` when available.
  /// \brief Check sensor entity is valid.
  public: bool SensorValid(const EntityComponentManager &_ecm) const
  {
    return nullptr !=
        _ecm.Component<components::Sensor>(this->cameraSensorEntity);
  }

  /// \todo(srmainwaring) replace with `gz::sim::Sensor` when available.
  /// \brief Get sensor name.
  public: std::optional<std::string> SensorName(
    const EntityComponentManager &_ecm) const
  {
    return _ecm.ComponentData<components::Name>(this->cameraSensorEntity);
  }

  /// \todo(srmainwaring) replace with `gz::sim::Sensor` when available.
  /// \brief Get sensor parent.
  public: std::optional<Entity> SensorParent(
    const EntityComponentManager &_ecm) const
  {
    auto parent =
        _ecm.Component<components::ParentEntity>(this->cameraSensorEntity);

    if (!parent)
    {
      return std::nullopt;
    }

    return std::optional<sim::Entity>(parent->Data());
  }

  /// \brief How a new field of view reaches the rendering camera.
  public: enum class ZoomMethod
  {
    /// \brief rendering::Camera::SetHFOV is enough.
    kHfov,
    /// \brief The rendering camera sets its field of view once, when it
    ///        creates its render texture, so SetHFOV has no effect later.
    ///        It applies a custom projection matrix every frame instead.
    ///        Not used for depth and RGBD cameras: with a custom projection
    ///        their point cloud comes out about 11% too wide.
    kProjection,
  };

  /// \brief Get the SDF of the camera sensor, and set sensorTypeId and
  ///        zoomMethod for its type.
  /// \return nullptr if the sensor is not a camera, thermal, segmentation
  ///         or boundingbox_camera sensor.
  public: sdf::Sensor *CameraSdf(EntityComponentManager &_ecm);

  /// \brief Type of the component holding the camera sensor SDF.
  public: ComponentTypeId sensorTypeId{kComponentTypeIdInvalid};

  /// \brief How a new field of view reaches the rendering camera.
  public: ZoomMethod zoomMethod{ZoomMethod::kHfov};

  /// \brief World occupied by the parent model.
  public: World world{kNullEntity};

  /// \brief The parent model.
  public: Model parentModel{kNullEntity};

  /// \brief Camera sensor.
  /// \todo(srmainwaring) replace with `gz::sim::Sensor` when available.
  // public: Sensor cameraSensor{kNullEntity};
  public: Entity cameraSensorEntity{kNullEntity};

  /// \brief Name of the camera.
  public: std::string cameraName;

  /// \brief Start of each log message, naming the camera, as several
  ///        vehicles can each carry a camera with the same sensor name.
  public: std::string LogPrefix() const
  {
    return "CameraZoomPlugin [" + this->cameraName + "]: ";
  }

  /// \brief Name of the topic to subscribe to zoom commands.
  public: std::string zoomTopic;

  /// \brief Former default zoom topic, /model/<model>/sensor/<sensor>/...,
  ///        still subscribed to for now. Empty when <topic> is set.
  public: std::string deprecatedZoomTopic;

  /// \brief True once a command on the deprecated topic was reported.
  public: std::atomic<bool> deprecatedZoomTopicReported{false};

  /// \brief Flag to mark if zoom command has changed.
  public: std::atomic<bool> zoomChanged{false};

  /// \brief Value of the most recently received zoom command.
  public: std::atomic<double> zoomCommand{1.0};

  /// \brief Reference horizontal field of view (radians), at zoom 1.
  ///        Set from the sensor's <horizontal_fov>.
  public: double refHfov{2.0};

  /// \brief Goal horizontal field of view (radians).
  public: std::atomic<double> goalHfov{2.0};

  /// \brief Current zoom factor.
  public: double curZoom{1.0};

  /// \brief Maximum zoom factor.
  public: double maxZoom{10.0};

  /// \brief Slew rate (meters change in focal length per second).
  ///        Default: infinity, which causes instant changes in focal length.
  public: double slewRate{std::numeric_limits<double>::infinity()};

  /// \brief Minimum zoom factor == 1.0.
  public: static constexpr double minZoom{1.0};

  /// \brief Flag set to true if the plugin is correctly initialised.
  public: bool isValidConfig{false};

  /// \brief Connections to event callbacks.
  public: std::vector<common::ConnectionPtr> connections;

  /// \brief Transport node for subscriptions.
  public: transport::Node node;

  /// \brief Reset the camera and scene when the tear down event is received.
  public: void OnRenderTeardown();

  //// \brief Pointer to the rendering scene
  public: rendering::ScenePtr scene;

  /// \brief Pointer to the rendering camera
  public: rendering::CameraPtr camera;

  /// \brief For a bounding box camera, the regular camera that renders the
  ///        image its boxes are drawn on. Zoomed together with camera.
  public: rendering::CameraPtr imageCamera;

  /// \brief Convert from focal length to FOV for a rectilinear lens
  /// \ref https://en.wikipedia.org/wiki/Focal_length
  /// @param sensorWidth Diagonal sensor width [meter]
  /// @param focalLength The focal length [meter]
  /// @return The field of view [rad]
  public: static double FocalLengthToFov(
      double sensorWidth, double focalLength);

  /// \brief Convert from FOV to focal length for a rectilinear lens
  /// \ref https://en.wikipedia.org/wiki/Focal_length
  /// @param sensorWidth Diagonal sensor width [meter]
  /// @param fov The field of view [rad]
  /// @return The focal length [meter]
  public: static double FovToFocalLength(
      double sensorWidth, double fov);

  /// @brief Compute diagonal sensor width given focal length and FOV
  /// @param focalLength Focal length [meter]
  /// @param fov Field of view [rad]
  /// @return Sensor width [m]
  public: static double SensorWidth(
      double focalLength, double fov);
};

//////////////////////////////////////////////////
void CameraZoomPlugin::Impl::OnZoom(const msgs::Double &_msg)
{
  this->zoomCommand = _msg.data();
  this->zoomChanged = true;
}

//////////////////////////////////////////////////
void CameraZoomPlugin::Impl::OnDeprecatedZoom(const msgs::Double &_msg)
{
  if (!this->deprecatedZoomTopicReported.exchange(true))
  {
    gzwarn << this->LogPrefix() << "zoom command on deprecated topic ["
           << this->deprecatedZoomTopic << "], which every camera with the "
           << "same model and sensor names shares. Use ["
           << this->zoomTopic << "].\n";
  }
  this->OnZoom(_msg);
}

//////////////////////////////////////////////////
void CameraZoomPlugin::Impl::InitialiseCamera()
{
  // Wait for render engine to be available.
  if (rendering::loadedEngines().empty())
  {
    return;
  }

  // Get scene.
  if (!this->scene)
  {
    this->scene = rendering::sceneFromFirstRenderEngine();
  }

  // Return if scene not ready or no sensors available.
  if (this->scene == nullptr ||
      !this->scene->IsInitialized() ||
      this->scene->SensorCount() == 0)
  {
    gzwarn << this->LogPrefix() << "no scene or camera sensors available.\n";
    return;
  }

  // Get camera.
  if (!this->camera)
  {
    auto sensor = this->scene->SensorByName(this->cameraName);
    if (!sensor)
    {
      gzerr << this->LogPrefix() << "unable to find the rendering sensor."
            << std::endl;
      return;
    }
    this->camera = std::dynamic_pointer_cast<rendering::Camera>(sensor);
    if (!this->camera)
    {
      gzerr << this->LogPrefix() << "the rendering sensor is not a camera."
            << std::endl;
      return;
    }
  }

  // gz-sensors renders a bounding box camera's image with a second, regular
  // camera named <sensor>_rgbCamera, and draws the boxes on it.
  if (this->sensorTypeId == components::BoundingBoxCamera::typeId &&
      !this->imageCamera)
  {
    const std::string imageCameraName = this->cameraName + "_rgbCamera";
    this->imageCamera = std::dynamic_pointer_cast<rendering::Camera>(
        this->scene->SensorByName(imageCameraName));
    if (!this->imageCamera)
    {
      gzerr << this->LogPrefix() << "unable to find camera ["
            << imageCameraName << "]." << std::endl;
      // try again on the next update
      this->camera.reset();
    }
  }
}

//////////////////////////////////////////////////
sdf::Sensor *CameraZoomPlugin::Impl::CameraSdf(EntityComponentManager &_ecm)
{
  const Entity entity = this->cameraSensorEntity;
  ComponentTypeId &typeId = this->sensorTypeId;
  if (auto *sensor = SensorSdf<components::Camera>(_ecm, entity, typeId))
  {
    this->zoomMethod = ZoomMethod::kHfov;
    return sensor;
  }
  sdf::Sensor *sensor = nullptr;
  if ((sensor = SensorSdf<components::ThermalCamera>(
          _ecm, entity, typeId)) ||
      (sensor = SensorSdf<components::SegmentationCamera>(
          _ecm, entity, typeId)) ||
      (sensor = SensorSdf<components::BoundingBoxCamera>(
          _ecm, entity, typeId)))
  {
    this->zoomMethod = ZoomMethod::kProjection;
    return sensor;
  }
  return nullptr;
}

//////////////////////////////////////////////////
void CameraZoomPlugin::Impl::OnRenderTeardown()
{
  gzdbg << this->LogPrefix() << "disabled.\n";

  this->camera.reset();
  this->imageCamera.reset();
  this->scene.reset();
  this->isValidConfig = false;
}

//////////////////////////////////////////////////
double CameraZoomPlugin::Impl::FocalLengthToFov(
    double sensorWidth, double focalLength)
{
  return 2 * std::atan2(sensorWidth, 2 * focalLength);
}

//////////////////////////////////////////////////
double CameraZoomPlugin::Impl::FovToFocalLength(
    double sensorWidth, double fov)
{
  // This is derived from FocalLengthToFov.
  return sensorWidth / (2 * std::tan(fov / 2));
}

//////////////////////////////////////////////////
double CameraZoomPlugin::Impl::SensorWidth(
    double focalLength, double fov)
{
  // This is derived from FocalLengthToFov.
  return 2 * std::tan(fov / 2) * focalLength;
}

//////////////////////////////////////////////////
//////////////////////////////////////////////////
CameraZoomPlugin::~CameraZoomPlugin() = default;

//////////////////////////////////////////////////
CameraZoomPlugin::CameraZoomPlugin() :
    impl(std::make_unique<CameraZoomPlugin::Impl>())
{
}

//////////////////////////////////////////////////
void CameraZoomPlugin::Configure(
    const Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    EntityComponentManager &_ecm,
    EventManager &_eventMgr)
{
  // Capture camera sensor.
  /// \todo(srmainwaring) replace with `gz::sim::Sensor` when available.
  // this->impl->cameraSensor = Sensor(_entity);
  // if (!this->impl->cameraSensor.Valid(_ecm))
  this->impl->cameraSensorEntity = _entity;
  if (!this->impl->SensorValid(_ecm))
  {
    // log-prefix: there is no camera to name
    gzerr << "CameraZoomPlugin must be attached to a camera sensor. "
             "Failed to initialize.\n";
    return;
  }

  // Display plugin load status.
  /// \todo(srmainwaring) replace with `gz::sim::Sensor` when available.
  // if (auto maybeName = this->impl->cameraSensor.Name(_ecm))
  if (!this->impl->SensorName(_ecm))
  {
    // log-prefix: the camera has no name
    gzerr << "CameraZoomPlugin - camera sensor has invalid name. "
             "Failed to initialize.\n";
    return;
  }

  // Name of the camera in the rendering scene, also used in log messages.
  this->impl->cameraName = RenderingSensorName(_entity, _ecm);
  gzdbg << this->impl->LogPrefix() << "attached to camera sensor.\n";

  // Retrieve parent model.
  /// \todo(srmainwaring) replace with `gz::sim::Sensor` when available.
  // if (auto maybeParentLink = this->impl->cameraSensor.Parent(_ecm))
  if (auto maybeParentLink = this->impl->SensorParent(_ecm))
  {
    Link link(maybeParentLink.value());
    if (link.Valid(_ecm))
    {
      if (auto maybeParentModel = link.ParentModel(_ecm))
      {
        this->impl->parentModel = maybeParentModel.value();
      }
    }
  }
  if (!this->impl->parentModel.Valid(_ecm))
  {
    gzerr << this->impl->LogPrefix() << "parent model not found. "
             "Failed to initialize.\n";
    return;
  }

  // Retrieve world entity.
  this->impl->world = World(
      _ecm.EntityByComponents(components::World()));
  if (!this->impl->world.Valid(_ecm))
  {
    gzerr << this->impl->LogPrefix() << "world not found. "
             "Failed to initialize.\n";
    return;
  }

  // The reference field of view is the sensor's own, at zoom 1.
  sdf::Sensor *sensorSdf = this->impl->CameraSdf(_ecm);
  const sdf::Camera *cameraSdf =
      sensorSdf ? sensorSdf->CameraSensor() : nullptr;
  if (!cameraSdf)
  {
    if (_ecm.Component<components::DepthCamera>(_entity) ||
        _ecm.Component<components::RgbdCamera>(_entity))
    {
      gzerr << this->impl->LogPrefix()
            << "zoom is not supported on depth_camera and "
               "rgbd_camera sensors: gz-rendering only applies a new field "
               "of view to them through a custom projection, and their point "
               "cloud is then wrong. Failed to initialize.\n";
    }
    else
    {
      gzerr << this->impl->LogPrefix()
            << "zoom is supported on camera, thermal, "
               "segmentation and boundingbox_camera sensors only. "
               "Failed to initialize.\n";
    }
    return;
  }
  this->impl->refHfov = cameraSdf->HorizontalFov().Radian();
  this->impl->goalHfov = this->impl->refHfov;

  // Parameters
  if (_sdf->HasElement("max_zoom"))
  {
    this->impl->maxZoom = _sdf->Get<double>("max_zoom");
  }
  if (_sdf->HasElement("slew_rate"))
  {
    this->impl->slewRate = _sdf->Get<double>("slew_rate");
  }

  // Configure zoom command topic: <topic>, or by default one that follows
  // the camera's scoped name, so that each camera has its own.
  {
    std::vector<std::string> topics;
    if (_sdf->HasElement("topic"))
    {
      topics.push_back(_sdf->Get<std::string>("topic"));
    }
    topics.push_back(ScopedZoomTopic(this->impl->cameraName));
    this->impl->zoomTopic = validTopic(topics);

    // The former default, /model/<model>/sensor/<sensor>/zoom/cmd_zoom, is
    // shared by every camera with the same model and sensor names, e.g. the
    // gimbals of several vehicles. Keep it working for now, with a warning.
    if (!_sdf->HasElement("topic"))
    {
      auto parentModelName = this->impl->parentModel.Name(_ecm);
      /// \todo(srmainwaring) replace with `gz::sim::Sensor` when available.
      auto sensorName = this->impl->SensorName(_ecm).value();
      this->impl->deprecatedZoomTopic = validTopic({"/model/" +
          parentModelName + "/sensor/" + sensorName + "/zoom/cmd_zoom"});
    }
  }

  // Subscriptions.
  this->impl->node.Subscribe(
      this->impl->zoomTopic,
      &CameraZoomPlugin::Impl::OnZoom, this->impl.get());
  gzdbg << this->impl->LogPrefix() << "subscribing to messages on "
         << "[" << this->impl->zoomTopic << "]\n";

  if (!this->impl->deprecatedZoomTopic.empty() &&
      this->impl->deprecatedZoomTopic != this->impl->zoomTopic)
  {
    this->impl->node.Subscribe(
        this->impl->deprecatedZoomTopic,
        &CameraZoomPlugin::Impl::OnDeprecatedZoom, this->impl.get());
    gzdbg << this->impl->LogPrefix() << "also subscribing to deprecated "
           << "topic [" << this->impl->deprecatedZoomTopic << "]\n";
  }

  // Connections
  this->impl->connections.push_back(
      _eventMgr.Connect<gz::sim::events::RenderTeardown>(
          std::bind(&CameraZoomPlugin::Impl::OnRenderTeardown,
          this->impl.get())));

  this->impl->isValidConfig = true;
}

//////////////////////////////////////////////////
void CameraZoomPlugin::PreUpdate(
    const UpdateInfo &_info,
    EntityComponentManager &_ecm)
{
  GZ_PROFILE("CameraZoomPlugin::PreUpdate");

  if (!this->impl->isValidConfig)
  {
    return;
  }

  // Set up the render connection.
  if (!this->impl->camera)
  {
    this->impl->InitialiseCamera();
    return;
  }

  /// \todo(srmainwaring) replace with `gz::sim::Sensor` when available.
  // Entity cameraEntity = this->impl->cameraSensor.Entity();
  Entity cameraEntity = this->impl->cameraSensorEntity;
  sdf::Sensor *sensorSdf = this->impl->CameraSdf(_ecm);
  if (!sensorSdf)
  {
    return;
  }

  if (this->impl->zoomChanged)
  {
    // Only calculate goal once each time zoom is changed.
    const auto requestedZoomCmd = this->impl->zoomCommand.load();
    const auto clampedZoomCmd = std::clamp(requestedZoomCmd,
      this->impl->minZoom, this->impl->maxZoom);
    if (std::abs(requestedZoomCmd - clampedZoomCmd) >
      std::numeric_limits<double>::epsilon())
    {
      gzwarn << this->impl->LogPrefix()
        << "requested zoom command of " << requestedZoomCmd
        << " has been clamped to " << clampedZoomCmd << ".\n";
    }
    this->impl->goalHfov = this->impl->refHfov / clampedZoomCmd;
    this->impl->zoomChanged = false;
  }

  // Update component.
  sdf::Camera *cameraSdf = sensorSdf->CameraSensor();
  if (!cameraSdf)
  {
    return;
  }

  const auto oldHfov = cameraSdf->HorizontalFov().Radian();

  // Goal is achieved, nothing to update.
  if (std::abs(this->impl->goalHfov - oldHfov) <
    std::numeric_limits<double>::epsilon())
  {
    return;
  }

  const auto curFocalLength = cameraSdf->LensFocalLength();

  // This value should be static every iteration.
  const auto sensorWidth = CameraZoomPlugin::Impl::SensorWidth(
    curFocalLength, oldHfov);
  const auto goalFocalLength = CameraZoomPlugin::Impl::FovToFocalLength(
    sensorWidth, this->impl->goalHfov);

  double newFocalLength;
  if (std::isfinite(this->impl->slewRate)) {
    // This is the amount of time passed since the last update.
    const auto dt = _info.dt;
    // How many meters the focal length could change per update loop
    const auto maxFocalLengthChange = this->impl->slewRate *
      std::chrono::duration<double>(dt).count();

    // How many meters the focal length should change this iteration
    const auto deltaFL = std::min(maxFocalLengthChange,
      std::abs(curFocalLength - goalFocalLength));

    if (goalFocalLength > curFocalLength)
    {
      newFocalLength = curFocalLength + deltaFL;
    }
    else
    {
      newFocalLength = curFocalLength - deltaFL;
    }
  } else {
    newFocalLength = goalFocalLength;
  }

  const auto newHfov = CameraZoomPlugin::Impl::FocalLengthToFov(
      sensorWidth, newFocalLength);
  // Update rendering camera with the latest focal length.
  cameraSdf->SetHorizontalFov(newHfov);
  _ecm.SetChanged(cameraEntity, this->impl->sensorTypeId,
    ComponentState::OneTimeChange);

  // Update rendering camera.
  this->impl->camera->SetHFOV(newHfov);
  if (this->impl->imageCamera)
  {
    this->impl->imageCamera->SetHFOV(newHfov);
  }
  if (this->impl->zoomMethod == Impl::ZoomMethod::kProjection)
  {
    this->impl->camera->SetProjectionMatrix(PerspectiveProjection(newHfov,
        this->impl->camera->AspectRatio(),
        this->impl->camera->NearClipPlane(),
        this->impl->camera->FarClipPlane()));
  }
}


//////////////////////////////////////////////////

}  // namespace systems
}
}  // namespace sim
}  // namespace gz

GZ_ADD_PLUGIN(
    gz::sim::systems::CameraZoomPlugin,
    gz::sim::System,
    gz::sim::systems::CameraZoomPlugin::ISystemConfigure,
    gz::sim::systems::CameraZoomPlugin::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(
    gz::sim::systems::CameraZoomPlugin,
    "CameraZoomPlugin")
