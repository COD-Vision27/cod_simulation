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

#ifndef GZ_SIM_SYSTEMS_OMNI_DRIVE_HH
#define GZ_SIM_SYSTEMS_OMNI_DRIVE_HH

#include <memory>

#include <gz/sim/System.hh>

namespace gz
{
namespace sim
{
namespace systems
{
class OmniDrivePrivate;

/// \brief Velocity controller for a chassis with two steerable drive wheels.
///
/// The commanded planar chassis velocity is converted to a steer angle and
/// wheel speed for every configured module. The omni support wheels remain
/// passive; their roller contacts supply the lateral degree of freedom.
class GZ_SIM_VISIBLE OmniDrive
    : public gz::sim::System,
      public ISystemConfigure,
      public ISystemPreUpdate
{
public:
  OmniDrive();
  ~OmniDrive() override = default;

public:
  void Configure(const Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 EntityComponentManager &_ecm,
                 EventManager &_eventMgr) override;

  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override;

private:
  std::unique_ptr<OmniDrivePrivate> dataPtr;
};
}  // namespace systems
}  // namespace sim
}  // namespace gz

#endif  // GZ_SIM_SYSTEMS_OMNI_DRIVE_HH
