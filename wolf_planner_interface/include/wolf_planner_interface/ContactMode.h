/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#pragma once

#include <array>
#include <cstddef>
#include <stdexcept>

namespace wolf_planner {

/** OCS2 mode bits are LF=8, RF=4, LH=2, RH=1. Wolf model vectors use LF,LH,RF,RH. */
inline std::array<bool, 4> decodeContactMode(std::size_t mode) {
  if (mode > 15) throw std::out_of_range("A quadruped contact mode must be in [0, 15]");
  return {{(mode & 8U) != 0, (mode & 2U) != 0, (mode & 4U) != 0, (mode & 1U) != 0}};
}

inline std::size_t encodeContactMode(const std::array<bool, 4>& contacts) {
  return 8U * contacts[0] + 2U * contacts[1] + 4U * contacts[2] + contacts[3];
}

}  // namespace wolf_planner
