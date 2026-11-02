/*
    unit_tests.cpp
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

#include <gtest/gtest.h>
#include <string>

using ::common::model::EBusProtocol;
using ::common::model::EHardwareType;
using ::conveyor_interface::conveyorCandidates;

// The candidate list is the order in which conveyor types are tried on a bus.
// A real TTL bus tries the Ned3Pro stepper (conveyor V3) first, then the legacy stepper (conveyor V2).
TEST(ConveyorCandidatesTest, ttlTriesNed3ProThenLegacyStepper)
{
  auto candidates = conveyorCandidates(EBusProtocol::TTL, false);
  ASSERT_EQ(candidates.size(), 2u);
  EXPECT_EQ(candidates[0].type, EHardwareType::NED3PRO_STEPPER);
  EXPECT_EQ(candidates[0].hardware_id, "niryo/conveyor3");
  EXPECT_EQ(candidates[1].type, EHardwareType::STEPPER);
  EXPECT_EQ(candidates[1].hardware_id, "niryo/conveyor2");
}

// A CAN bus (Ned, One) only knows the legacy stepper: exactly one candidate, no fallback.
TEST(ConveyorCandidatesTest, canHasOnlyLegacyStepper)
{
  auto candidates = conveyorCandidates(EBusProtocol::CAN, false);
  ASSERT_EQ(candidates.size(), 1u);
  EXPECT_EQ(candidates[0].type, EHardwareType::STEPPER);
  EXPECT_EQ(candidates[0].hardware_id, "niryo/conveyor2");
}

// In simulation the fake stepper is the only candidate, whatever the bus.
TEST(ConveyorCandidatesTest, simulationUsesFakeStepperOnly)
{
  for (auto protocol : { EBusProtocol::TTL, EBusProtocol::CAN })
  {
    auto candidates = conveyorCandidates(protocol, true);
    ASSERT_EQ(candidates.size(), 1u);
    EXPECT_EQ(candidates[0].type, EHardwareType::FAKE_STEPPER_MOTOR);
    EXPECT_EQ(candidates[0].hardware_id, "niryo/conveyor3");
  }
}

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
