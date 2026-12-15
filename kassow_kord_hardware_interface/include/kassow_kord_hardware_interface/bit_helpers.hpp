// Copyright (c) 2026 b»robotized
// All rights reserved.
//
// Proprietary License
//
// Unauthorized copying of this file, via any medium is strictly prohibited.
// The file is considered confidential

#ifndef KASSOW_KORD_HARDWARE_INTERFACE__BIT_HELPERS_HPP_
#define KASSOW_KORD_HARDWARE_INTERFACE__BIT_HELPERS_HPP_

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace kassow_kord_hardware_interface
{
namespace bit_helpers
{

// A bitfield is a collection of bits, for example the last IO command.
// A mask selects the bits that change, for example the result of get_bits_to_enable().
[[nodiscard]] inline bool is_set(uint64_t bitfield, size_t i) { return (bitfield >> i) & 0x1u; }

[[nodiscard]] inline uint64_t set(uint64_t bitfield, size_t i) { return bitfield | (1ULL << i); }

[[nodiscard]] inline uint64_t clear(uint64_t bitfield, size_t i) { return bitfield & ~(1ULL << i); }

[[nodiscard]] inline double bit_to_double(bool bit) { return bit ? 1.0 : 0.0; }

[[nodiscard]] inline bool double_to_bit(double cmd) { return cmd > 0.5; }

// The bits that change from 0 to 1 between the current and the desired bitfield.
[[nodiscard]] inline uint64_t get_bits_to_enable(uint64_t desired, uint64_t current)
{
  return desired & ~current;
}

// The bits that change from 1 to 0 between the current and the desired bitfield.
[[nodiscard]] inline uint64_t get_bits_to_disable(uint64_t desired, uint64_t current)
{
  return ~desired & current;
}

}  // namespace bit_helpers
}  // namespace kassow_kord_hardware_interface

#endif  // KASSOW_KORD_HARDWARE_INTERFACE__BIT_HELPERS_HPP_
