// Copyright (c) 2026 b»robotized
// All rights reserved.
//
// Proprietary License
//
// Unauthorized copying of this file, via any medium is strictly prohibited.
// The file is considered confidential

#ifndef KASSOW_KORD_HARDWARE_INTERFACE__KORD_VERSION_HPP_
#define KASSOW_KORD_HARDWARE_INTERFACE__KORD_VERSION_HPP_

#include <array>
#include <cstdio>
#include <optional>
#include <string>

namespace kassow_kord_hardware_interface
{
constexpr char KORD_VERSIONS_README[] =
  "https://github.com/b-robotized/kassow_kord_driver#4-check-the-kord-versions";

/// @brief Reads major, minor and patch from a version text such as "3.1.0" or "v3.1.0-rc1".
inline std::optional<std::array<unsigned int, 3>> parse_version(const std::string & text)
{
  std::array<unsigned int, 3> version{};
  const char * start = text.c_str() + (text.rfind('v', 0) == 0 ? 1 : 0);
  if (std::sscanf(start, "%u.%u.%u", &version[0], &version[1], &version[2]) != 3)
  {
    return std::nullopt;
  }
  return version;
}

/// @brief Compares the version of the CBun with the version of kord-api.
/// Returns a warning that names the older one, or an empty text if the versions are the same.
inline std::string version_warning(const std::string & cbun, const std::string & api)
{
  const auto cbun_version = parse_version(cbun);
  const auto api_version = parse_version(api);
  std::string warning;
  if (!cbun_version || !api_version)
  {
    warning = "Cannot compare the KORD CBun version '" + cbun + "' with the kord-api version '" +
              api + "'.";
  }
  else if (*cbun_version < *api_version)
  {
    warning = "The KORD CBun " + cbun + " is older than kord-api " + api +
              ". Please update the CBun on the robot to " + api + ".";
  }
  else if (*api_version < *cbun_version)
  {
    warning = "kord-api " + api + " is older than the KORD CBun " + cbun +
              ". Please update kord-api in the driver to " + cbun + ".";
  }
  else
  {
    return "";
  }
  return warning + " See the README: " + KORD_VERSIONS_README;
}

}  // namespace kassow_kord_hardware_interface

#endif  // KASSOW_KORD_HARDWARE_INTERFACE__KORD_VERSION_HPP_
