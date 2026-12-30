// Copyright (c) 2026 b»robotized
// All rights reserved.
//
// Proprietary License
//
// Unauthorized copying of this file, via any medium is strictly prohibited.
// The file is considered confidential

#include <gmock/gmock.h>

#include "kassow_kord_hardware_interface/kord_version.hpp"

using namespace kassow_kord_hardware_interface;  // NOLINT(build/namespaces)
using ::testing::HasSubstr;

TEST(KordVersion, same_version_gives_no_warning)
{
  EXPECT_EQ(version_warning("3.1.0", "3.1.0"), "");
  EXPECT_EQ(version_warning("v3.1.0", "3.1.0"), "");
}

TEST(KordVersion, older_cbun_asks_for_a_cbun_update)
{
  const auto warning = version_warning("3.0.1", "3.1.0");
  EXPECT_THAT(warning, HasSubstr("update the CBun on the robot to 3.1.0"));
  EXPECT_THAT(warning, HasSubstr(KORD_VERSIONS_README));
}

TEST(KordVersion, older_api_asks_for_an_api_update)
{
  EXPECT_THAT(
    version_warning("3.10.0", "3.9.0"), HasSubstr("update kord-api in the driver to 3.10.0"));
}

TEST(KordVersion, unreadable_version_gives_a_warning)
{
  EXPECT_THAT(version_warning("", "3.1.0"), HasSubstr("Cannot compare"));
  EXPECT_THAT(version_warning("3.1", "3.1.0"), HasSubstr("Cannot compare"));
}
