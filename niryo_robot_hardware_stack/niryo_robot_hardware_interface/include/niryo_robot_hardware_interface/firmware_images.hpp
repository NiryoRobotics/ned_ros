/*
firmware_images.hpp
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
along with this program.  If not, see <http:// www.gnu.org/licenses/>.
*/

#ifndef FIRMWARE_IMAGES_HPP
#define FIRMWARE_IMAGES_HPP

#include <array>
#include <filesystem>
#include <optional>
#include <string>

namespace niryo_robot_hardware_interface
{
/// Major, minor and patch of a firmware version, ordered for comparison.
using FirmwareVersion = std::array<int, 3>;

/**
 * @brief Parses a version read from a board ("1.0.1")
 */
std::optional<FirmwareVersion> parseFirmwareVersion(const std::string &version);

/**
 * @brief Highest version among the firmware images of a directory ("ned3-ef-stm_1.0.1.img")
 * @return nullopt if the directory does not exist or holds no valid image
 */
std::optional<FirmwareVersion> latestFirmwareImage(const std::filesystem::path &images_dir);

std::string toString(const FirmwareVersion &version);

/**
 * @brief The firmware gate applies to the robots whose boards the system software flashes
 * @return false for the Niryo One and the Ned ("one", "ned")
 */
bool isFirmwareGateEnabled(const std::string &hardware_version);

}  // namespace niryo_robot_hardware_interface
#endif
