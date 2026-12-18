/**
 * \file motion_mode_ranges.hpp
 * \brief
 *    Value ranges and bit widths of the fields of the motion mode command (0x400) and its reply (0x500)
*/

#ifndef MYACTUATOR_RMD__PROTOCOL__MOTION_MODE_RANGES
#define MYACTUATOR_RMD__PROTOCOL__MOTION_MODE_RANGES
#pragma once

#include <cmath>
#include <cstdint>


namespace myactuator_rmd {
  namespace motion_mode {

    /**\class Range
     * \brief
     *    A field of a motion mode frame: the value range [min, max] mapped linearly onto an unsigned
     *    integer of the given number of bits
    */
    struct Range {
      float min;
      float max;
      int bits;

      /**\fn toRaw
       * \brief
       *    Maps a value onto the field's integer, clamped to the range and rounded to the nearest step
      */
      [[nodiscard]]
      std::uint16_t toRaw(float const value) const noexcept {
        float p {(value - min)/(max - min)};
        if (p < 0.0f) p = 0.0f;
        if (p > 1.0f) p = 1.0f;
        return static_cast<std::uint16_t>(std::lround(p*static_cast<float>(maxRaw())));
      }

      /**\fn fromRaw
       * \brief
       *    Maps the field's integer back onto its value
      */
      [[nodiscard]]
      constexpr float fromRaw(std::uint16_t const raw) const noexcept {
        return static_cast<float>(raw)*(max - min)/static_cast<float>(maxRaw()) + min;
      }

      [[nodiscard]]
      constexpr std::uint16_t maxRaw() const noexcept {
        return static_cast<std::uint16_t>((1u << bits) - 1u);
      }
    };

    // Ranges confirmed on D1's motors. The V4.4 manual's MIT ranges (p +-12.566 rad, kd 0-50,
    // t_ff +-max torque) do NOT apply to them.
    inline constexpr Range position {-12.5f, 12.5f, 16};             // rad
    inline constexpr Range velocity {-45.0f, 45.0f, 12};             // rad/s
    inline constexpr Range kp {0.0f, 500.0f, 12};
    inline constexpr Range kd {0.0f, 5.0f, 12};
    inline constexpr Range feedforward_torque {-24.0f, 24.0f, 12};   // Nm
    // The reply's torque is normalized: multiply by the actuator's max torque to get Nm
    inline constexpr Range reply_position {position};
    inline constexpr Range reply_velocity {velocity};
    inline constexpr Range reply_normalized_torque {-1.0f, 1.0f, 12};

  }
}

#endif // MYACTUATOR_RMD__PROTOCOL__MOTION_MODE_RANGES
