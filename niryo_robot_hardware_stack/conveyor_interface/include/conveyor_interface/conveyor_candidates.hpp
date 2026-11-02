/*
    conveyor_candidates.hpp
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

#ifndef CONVEYOR_INTERFACE_CONVEYOR_CANDIDATES_HPP
#define CONVEYOR_INTERFACE_CONVEYOR_CANDIDATES_HPP

#include <string>
#include <vector>

#include "common/model/bus_protocol_enum.hpp"
#include "common/model/hardware_type_enum.hpp"

namespace conveyor_interface
{
/**
 * @brief A conveyor type that may answer on a bus: the driver (hardware type) to try and the
 * hardware id reported to clients when it does.
 */
struct ConveyorCandidate
{
  common::model::EHardwareType type;
  std::string hardware_id;
};

/**
 * @brief conveyorCandidates
 * @param protocol the bus the conveyor is looked for on
 * @param use_simu_conveyor true in simulation (fake drivers)
 * @return the candidate types, in the order they must be tried. The first one whose driver accepts
 * the motor (model number check) wins.
 */
std::vector<ConveyorCandidate> conveyorCandidates(common::model::EBusProtocol protocol, bool use_simu_conveyor);

}  // namespace conveyor_interface

#endif  // CONVEYOR_INTERFACE_CONVEYOR_CANDIDATES_HPP
