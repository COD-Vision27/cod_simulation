// Copyright 2026
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <gz/common/Util.hh>
#include <gz/msgs/twist.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/transport/Node.hh>

#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/JointVelocityCmd.hh>

#include <gz/math/Vector3.hh>

#include "OmniDrive.hh"

using namespace gz;
using namespace sim;
using namespace systems;

namespace
{
constexpr double kPi = 3.14159265358979323846;

double Clamp(double _value, double _limit)
{
  return std::max(-_limit, std::min(_limit, _value));
}

double WrapAngle(double _angle)
{
  return std::remainder(_angle, 2.0 * kPi);
}
}  // namespace

class gz::sim::systems::OmniDrivePrivate
{
public:
  struct Module
  {
    std::string steerJointName;
    std::string wheelJointName;
    Joint steerJoint{kNullEntity};
    Joint wheelJoint{kNullEntity};
    math::Vector3d wheelPosition{0, 0, 0};
    double wheelRadius{0.05};
    double steerAxisSign{1.0};
    double wheelAxisSign{1.0};

    /// \brief True while the module is running the wheel backwards because the
    /// steering took the shorter path through a 180 degree turn.
    bool flipped{false};

    /// \brief Wheel velocity actually commanded on the previous step, used to
    /// rate limit the command.
    double lastWheelVelocity{0.0};
  };

public:
  void OnCmdVel(const gz::msgs::Twist &_msg);

public:
  transport::Node node;
  Model model{kNullEntity};
  std::vector<Module> modules;

  double maxSteerVelocity{8.0};
  double maxWheelVelocity{35.0};
  double steerGain{8.0};
  double steerTolerance{0.035};

  /// \brief Seconds (simulation time) without a fresh cmd_vel before the
  /// target velocity is zeroed. Zero, the default, disables the timeout and
  /// keeps the last received command forever.
  double cmdTimeout{0.0};

  /// \brief Number of cmd_vel messages received so far.
  std::atomic<uint64_t> cmdCount{0};

  /// \brief cmdCount value observed during the previous PreUpdate.
  uint64_t lastCmdCount{0};

  /// \brief Simulation time at which the newest cmd_vel was consumed.
  std::chrono::steady_clock::duration lastCmdSimTime{0};

  /// \brief Time constant of the first-order low-pass applied to cmd_vel.
  /// Zero disables the filter.
  double cmdFilterTau{0.03};

  /// \brief Wheel acceleration limit in rad/s^2. Zero removes the limit.
  double maxWheelAcceleration{100.0};

  /// \brief Steering error above which the module flips through 180 degrees.
  double flipEnterAngle{1.7453292519943295};

  /// \brief Steering error below which a flipped module unflips. Must be
  /// smaller than flipEnterAngle so the decision has hysteresis.
  double flipReleaseAngle{1.3962634015954636};

  /// \brief Low-pass filter state for the chassis velocity command.
  double filteredVx{0.0};
  double filteredVy{0.0};
  double filteredWz{0.0};
  bool filterInitialized{false};

  std::mutex targetVelMutex;
  msgs::Twist targetVel;
};

OmniDrive::OmniDrive()
    : dataPtr(std::make_unique<OmniDrivePrivate>())
{
}

void OmniDrive::Configure(const Entity &_entity,
                          const std::shared_ptr<const sdf::Element> &_sdf,
                          EntityComponentManager &_ecm,
                          EventManager & /*_eventMgr*/)
{
  this->dataPtr->model = Model(_entity);
  if (!this->dataPtr->model.Valid(_ecm))
  {
    gzerr << "OmniDrive must be attached to a model entity." << std::endl;
    return;
  }

  this->dataPtr->maxSteerVelocity =
      _sdf->Get<double>("max_steer_velocity", 8.0).first;
  this->dataPtr->maxWheelVelocity =
      _sdf->Get<double>("max_wheel_velocity", 35.0).first;
  this->dataPtr->steerGain =
      _sdf->Get<double>("steer_gain", 8.0).first;
  this->dataPtr->steerTolerance =
      _sdf->Get<double>("steer_tolerance", 0.035).first;
  this->dataPtr->cmdTimeout =
      _sdf->Get<double>("cmd_timeout", 0.0).first;
  this->dataPtr->cmdFilterTau =
      _sdf->Get<double>("cmd_filter_tau", 0.03).first;
  this->dataPtr->maxWheelAcceleration =
      _sdf->Get<double>("max_wheel_acceleration", 100.0).first;
  this->dataPtr->flipEnterAngle =
      _sdf->Get<double>("flip_enter_angle", 1.7453292519943295).first;
  this->dataPtr->flipReleaseAngle =
      _sdf->Get<double>("flip_release_angle", 1.3962634015954636).first;

  for (auto moduleElem = _sdf->FindElement("module");
       moduleElem;
       moduleElem = moduleElem->GetNextElement("module"))
  {
    OmniDrivePrivate::Module module;
    module.steerJointName =
        moduleElem->Get<std::string>("steer_joint", "").first;
    module.wheelJointName =
        moduleElem->Get<std::string>("wheel_joint", "").first;
    const auto positionText =
        moduleElem->Get<std::string>("wheel_position", "0 0 0").first;
    module.wheelPosition = math::Vector3d::Zero;
    std::stringstream positionStream(positionText);
    positionStream >> module.wheelPosition.X() >>
        module.wheelPosition.Y() >> module.wheelPosition.Z();
    module.wheelRadius =
        moduleElem->Get<double>("wheel_radius", 0.05).first;
    module.steerAxisSign =
        moduleElem->Get<double>("steer_axis_sign", 1.0).first;
    module.wheelAxisSign =
        moduleElem->Get<double>("wheel_axis_sign", 1.0).first;

    if (module.steerJointName.empty() || module.wheelJointName.empty() ||
        module.wheelRadius <= 0.0)
    {
      gzerr << "OmniDrive module is missing a joint name or has an invalid "
            << "wheel radius." << std::endl;
      return;
    }

    const auto steerEntity =
        this->dataPtr->model.JointByName(_ecm, module.steerJointName);
    const auto wheelEntity =
        this->dataPtr->model.JointByName(_ecm, module.wheelJointName);
    if (steerEntity == kNullEntity || wheelEntity == kNullEntity)
    {
      gzerr << "OmniDrive could not find steering joint ["
            << module.steerJointName << "] or wheel joint ["
            << module.wheelJointName << "]." << std::endl;
      return;
    }

    module.steerJoint = Joint(steerEntity);
    module.wheelJoint = Joint(wheelEntity);
    module.steerJoint.EnablePositionCheck(_ecm);
    module.steerJoint.EnableVelocityCheck(_ecm);
    module.wheelJoint.EnableVelocityCheck(_ecm);
    this->dataPtr->modules.push_back(module);
  }

  if (this->dataPtr->modules.empty())
  {
    gzerr << "OmniDrive requires at least one <module>." << std::endl;
    return;
  }

  std::string defaultTopic{
      "/model/" + this->dataPtr->model.Name(_ecm) + "/cmd_vel"};
  const std::string topic =
      _sdf->Get<std::string>("topic", defaultTopic).first;
  this->dataPtr->node.Subscribe(
      topic, &OmniDrivePrivate::OnCmdVel, this->dataPtr.get());

  gzmsg << "OmniDrive controlling " << this->dataPtr->modules.size()
        << " steering modules and subscribing to [" << topic << "]."
        << std::endl;
  gzmsg << "OmniDrive steer_gain=" << this->dataPtr->steerGain
        << " max_steer_velocity=" << this->dataPtr->maxSteerVelocity
        << " max_wheel_velocity=" << this->dataPtr->maxWheelVelocity
        << " steer_tolerance=" << this->dataPtr->steerTolerance
        << " cmd_timeout=" << this->dataPtr->cmdTimeout
        << " cmd_filter_tau=" << this->dataPtr->cmdFilterTau
        << " max_wheel_acceleration=" << this->dataPtr->maxWheelAcceleration
        << " flip_enter_angle=" << this->dataPtr->flipEnterAngle
        << " flip_release_angle=" << this->dataPtr->flipReleaseAngle
        << std::endl;
}

void OmniDrive::PreUpdate(const gz::sim::UpdateInfo &_info,
                          gz::sim::EntityComponentManager &_ecm)
{
  if (_info.paused)
  {
    return;
  }

  msgs::Twist target;
  {
    std::lock_guard<std::mutex> lock(this->dataPtr->targetVelMutex);
    target = this->dataPtr->targetVel;
  }

  // Track when the newest command arrived so that a stale command can be
  // dropped instead of being held forever. The bookkeeping uses simulation
  // time, so a low real time factor does not trigger a false timeout.
  const uint64_t cmdCount =
      this->dataPtr->cmdCount.load(std::memory_order_relaxed);
  if (cmdCount != this->dataPtr->lastCmdCount)
  {
    this->dataPtr->lastCmdCount = cmdCount;
    this->dataPtr->lastCmdSimTime = _info.simTime;
  }
  else if (this->dataPtr->cmdTimeout > 0.0)
  {
    const auto timeout =
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(this->dataPtr->cmdTimeout));
    if (cmdCount == 0 ||
        (_info.simTime - this->dataPtr->lastCmdSimTime) > timeout)
    {
      target.Clear();
    }
  }

  const double dt = std::chrono::duration<double>(_info.dt).count();

  // First-order low-pass on the chassis velocity command. A navigation stack
  // republishes cmd_vel many times per second and the instantaneous direction
  // of each sample is noisy. Without filtering, every sample becomes a new
  // steering target and the modules chase it forever.
  double vx = target.linear().x();
  double vy = target.linear().y();
  double wz = target.angular().z();
  const double tau = this->dataPtr->cmdFilterTau;
  if (tau > 0.0 && dt > 0.0 && this->dataPtr->filterInitialized)
  {
    const double alpha = 1.0 - std::exp(-dt / tau);
    vx = this->dataPtr->filteredVx + alpha * (vx - this->dataPtr->filteredVx);
    vy = this->dataPtr->filteredVy + alpha * (vy - this->dataPtr->filteredVy);
    wz = this->dataPtr->filteredWz + alpha * (wz - this->dataPtr->filteredWz);
  }
  this->dataPtr->filteredVx = vx;
  this->dataPtr->filteredVy = vy;
  this->dataPtr->filteredWz = wz;
  this->dataPtr->filterInitialized = true;

  for (auto &module : this->dataPtr->modules)
  {
    const auto position = module.steerJoint.Position(_ecm);
    const double currentAngle = position ? position->front() : 0.0;

    // Contact velocity of this module in the chassis frame.
    const double moduleVx = vx - wz * module.wheelPosition.Y();
    const double moduleVy = vy + wz * module.wheelPosition.X();
    const double speed = std::hypot(moduleVx, moduleVy);

    double steerDelta = 0.0;
    double wheelTarget = 0.0;
    if (speed > 1e-4)
    {
      const double desiredAngle = std::atan2(moduleVy, moduleVx);
      steerDelta = WrapAngle(desiredAngle - currentAngle);

      // A wheel is equivalent under a 180 degree turn, so the module may take
      // the shorter steering path and reverse the wheel. The decision uses
      // hysteresis: without it, an error hovering around 90 degrees flips the
      // module back and forth every few steps and the wheel sign reverses
      // with it, which reads as a violent shudder.
      if (module.flipped)
      {
        if (std::abs(steerDelta) < this->dataPtr->flipReleaseAngle)
        {
          module.flipped = false;
        }
      }
      else if (std::abs(steerDelta) > this->dataPtr->flipEnterAngle)
      {
        module.flipped = true;
      }

      double signedSpeed = speed;
      if (module.flipped)
      {
        steerDelta = steerDelta > 0.0 ? steerDelta - kPi : steerDelta + kPi;
        signedSpeed = -speed;
      }

      // Keep the wheel spinning while the module is still steering. Only the
      // component of the contact velocity along the desired direction drives
      // the chassis, and that component scales with cos(delta), so derate by
      // it instead of stopping the wheel.
      const double alignment = std::cos(steerDelta);
      wheelTarget = Clamp(
          signedSpeed * alignment / module.wheelRadius,
          this->dataPtr->maxWheelVelocity);
    }
    else
    {
      module.flipped = false;
    }

    // Rate limit the wheel command. The velocity servo can otherwise ask for a
    // step change that needs far more force than the tyre contact can
    // transmit, so the wheel spins up, loses grip, and the chassis shudders.
    const double maxWheelAcceleration = this->dataPtr->maxWheelAcceleration;
    if (maxWheelAcceleration > 0.0 && dt > 0.0)
    {
      const double maxStep = maxWheelAcceleration * dt;
      wheelTarget = module.lastWheelVelocity +
          Clamp(wheelTarget - module.lastWheelVelocity, maxStep);
    }
    const double wheelVelocity = wheelTarget;
    module.lastWheelVelocity = wheelVelocity;

    // steerTolerance now only acts as a deadband that keeps the steering
    // motor from hunting forever around the target angle.
    double steerVelocity = 0.0;
    if (std::abs(steerDelta) > this->dataPtr->steerTolerance)
    {
      steerVelocity = Clamp(
          this->dataPtr->steerGain * steerDelta,
          this->dataPtr->maxSteerVelocity);
    }

    module.steerJoint.SetVelocity(
        _ecm, {module.steerAxisSign * steerVelocity});
    module.wheelJoint.SetVelocity(
        _ecm, {module.wheelAxisSign * wheelVelocity});

  }
}

void OmniDrivePrivate::OnCmdVel(const gz::msgs::Twist &_msg)
{
  {
    std::lock_guard<std::mutex> lock(this->targetVelMutex);
    this->targetVel = _msg;
  }
  this->cmdCount.fetch_add(1, std::memory_order_relaxed);
}

GZ_ADD_PLUGIN(OmniDrive,
              gz::sim::System,
              OmniDrive::ISystemConfigure,
              OmniDrive::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(OmniDrive, "gz::sim::systems::OmniDrive")
