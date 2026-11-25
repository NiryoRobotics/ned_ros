/*
firmware_images_test.cpp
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

#include <gtest/gtest.h>
#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <string>

#include "niryo_robot_hardware_interface/firmware_images.hpp"

using niryo_robot_hardware_interface::FirmwareVersion;
using niryo_robot_hardware_interface::isFirmwareGateEnabled;
using niryo_robot_hardware_interface::latestFirmwareImage;
using niryo_robot_hardware_interface::parseFirmwareVersion;

namespace fs = std::filesystem;

class FirmwareImagesTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    _dir = fs::temp_directory_path() / ("firmware_images_test_" + std::to_string(::getpid()));
    fs::create_directories(_dir);
  }

  void TearDown() override
  {
    fs::remove_all(_dir);
  }

  void touch(const std::string &name)
  {
    std::ofstream(_dir / name).put('\0');
  }

  fs::path _dir;
};

TEST(ParseFirmwareVersion, readsBoardVersions)
{
  EXPECT_EQ(parseFirmwareVersion("1.0.1"), (FirmwareVersion{ 1, 0, 1 }));
  EXPECT_EQ(parseFirmwareVersion("1.0.34"), (FirmwareVersion{ 1, 0, 34 }));
}

TEST(ParseFirmwareVersion, rejectsInvalidVersions)
{
  EXPECT_FALSE(parseFirmwareVersion(""));
  EXPECT_FALSE(parseFirmwareVersion("1.0"));
  EXPECT_FALSE(parseFirmwareVersion("1.0.1-dirty"));
}

TEST(ParseFirmwareVersion, comparesNumerically)
{
  EXPECT_LT(*parseFirmwareVersion("1.0.9"), *parseFirmwareVersion("1.0.10"));
  EXPECT_LT(*parseFirmwareVersion("1.0.5"), *parseFirmwareVersion("1.1.0"));
}

TEST_F(FirmwareImagesTest, returnsTheHighestImage)
{
  touch("ned3-ef-stm_1.0.1.img");
  touch("ned3-ef-stm_1.0.10.img");
  touch("ned3-ef-stm_1.0.9.img");
  EXPECT_EQ(latestFirmwareImage(_dir), (FirmwareVersion{ 1, 0, 10 }));
}

TEST_F(FirmwareImagesTest, ignoresOtherFiles)
{
  touch("ned-stepper-stm_1.0.34.img");
  touch("ned-stepper-stm_9.9.9.bin");
  touch("readme.txt");
  EXPECT_EQ(latestFirmwareImage(_dir), (FirmwareVersion{ 1, 0, 34 }));
}

TEST_F(FirmwareImagesTest, emptyDirectoryHasNoImage)
{
  EXPECT_FALSE(latestFirmwareImage(_dir));
}

TEST_F(FirmwareImagesTest, missingDirectoryHasNoImage)
{
  EXPECT_FALSE(latestFirmwareImage(_dir / "missing"));
}

TEST(IsFirmwareGateEnabled, disabledOnNiryoOneAndNed)
{
  EXPECT_FALSE(isFirmwareGateEnabled("one"));
  EXPECT_FALSE(isFirmwareGateEnabled("ned"));
}

TEST(IsFirmwareGateEnabled, enabledOnNed2AndNed3pro)
{
  EXPECT_TRUE(isFirmwareGateEnabled("ned2"));
  EXPECT_TRUE(isFirmwareGateEnabled("ned3pro"));
}

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
