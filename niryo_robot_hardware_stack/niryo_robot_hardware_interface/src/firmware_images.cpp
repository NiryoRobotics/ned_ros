/*
firmware_images.cpp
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

#include "niryo_robot_hardware_interface/firmware_images.hpp"

#include <regex>  // NOLINT [build/c++11]
#include <string>
#include <system_error>  // NOLINT [build/c++11]

namespace niryo_robot_hardware_interface
{
namespace
{
// A firmware image is recognized only if its file name is <model>-<board>-stm_<X>.<Y>.<Z>.img,
// for example "ned3pro-ef-stm_1.0.1.img":
//   <model>: ned3, ned3pro, ned or lcdbox
//   <board>: stepper or ef (end effector)
// Files with any other name are ignored. The system software uses the same naming.
const std::regex
    IMAGE_NAME_REGEX(R"(^(ned3(pro)?|ned|lcdbox)-(stepper|ef)-stm_v?([0-9]{1,2})\.([0-9]{1,2})\.([0-9]{1,2}))");
const std::regex BOARD_VERSION_REGEX(R"(^v?([0-9]+)\.([0-9]+)\.([0-9]+)$)");

FirmwareVersion toVersion(const std::smatch &match, size_t first_group)
{
  return { std::stoi(match[first_group]), std::stoi(match[first_group + 1]), std::stoi(match[first_group + 2]) };
}
}  // namespace

std::optional<FirmwareVersion> parseFirmwareVersion(const std::string &version)
{
  std::smatch match;
  if (!std::regex_match(version, match, BOARD_VERSION_REGEX))
    return std::nullopt;

  return toVersion(match, 1);
}

std::optional<FirmwareVersion> latestFirmwareImage(const std::filesystem::path &images_dir)
{
  std::error_code error;
  std::filesystem::directory_iterator it(images_dir, error);
  if (error)
    return std::nullopt;

  std::optional<FirmwareVersion> latest;
  for (const auto &entry : it)
  {
    const std::string name = entry.path().filename().string();
    std::smatch match;
    if (name.find(".img") == std::string::npos || !std::regex_search(name, match, IMAGE_NAME_REGEX))
      continue;

    const FirmwareVersion version = toVersion(match, 4);
    if (!latest || *latest < version)
      latest = version;
  }

  return latest;
}

std::string toString(const FirmwareVersion &version)
{
  return std::to_string(version[0]) + "." + std::to_string(version[1]) + "." + std::to_string(version[2]);
}

bool isFirmwareGateEnabled(const std::string &hardware_version)
{
  return "one" != hardware_version && "ned" != hardware_version;
}

}  // namespace niryo_robot_hardware_interface
