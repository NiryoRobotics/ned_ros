/*
    conveyor_candidates.cpp
    Copyright (C) 2026 Niryo
    All rights reserved.

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <http:www.gnu.org/licenses/>.
*/

#include "conveyor_interface/conveyor_candidates.hpp"

#include <string>
#include <vector>

namespace conveyor_interface
{
namespace
{
constexpr auto CONVEYOR_V2_HWID = "niryo/conveyor2";
constexpr auto CONVEYOR_V3_HWID = "niryo/conveyor3";
}  // namespace

std::vector<ConveyorCandidate> conveyorCandidates(common::model::EBusProtocol protocol, bool use_simu_conveyor)
{
  using common::model::EBusProtocol;
  using common::model::EHardwareType;

  if (use_simu_conveyor)
  {
    return { { EHardwareType::FAKE_STEPPER_MOTOR, CONVEYOR_V3_HWID } };
  }

  if (protocol == EBusProtocol::TTL)
  {
    // conveyor V3 (Ned3Pro stepper family) first, legacy conveyor V2 as fallback
    return { { EHardwareType::NED3PRO_STEPPER, CONVEYOR_V3_HWID }, { EHardwareType::STEPPER, CONVEYOR_V2_HWID } };
  }

  // CAN (Ned, One): legacy stepper only
  return { { EHardwareType::STEPPER, CONVEYOR_V2_HWID } };
}

}  // namespace conveyor_interface
