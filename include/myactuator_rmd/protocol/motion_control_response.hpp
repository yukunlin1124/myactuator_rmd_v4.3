/**
 * \file motion_control_response.hpp
 * \brief Response for the 0x400 Motion Control Command
 * Parses the echo of parameters sent back by the actuator.
 */

#ifndef MYACTUATOR_RMD__PROTOCOL__MOTION_CONTROL_RESPONSE
#define MYACTUATOR_RMD__PROTOCOL__MOTION_CONTROL_RESPONSE
#pragma once

#include <array>
#include <cstdint>

#include "myactuator_rmd/protocol/message.hpp"
#include "myactuator_rmd/protocol/motion_mode_ranges.hpp"

namespace myactuator_rmd {

  class SetMotionModeResponse: public Message {
    public:
      /**
       * \brief Constructor
       * \param[in] data The raw 8-byte response from the CAN bus
       */
      SetMotionModeResponse(std::array<std::uint8_t, 8> const& data)
      : Message{data} {
        return;
      }

      SetMotionModeResponse() = delete;
      SetMotionModeResponse(SetMotionModeResponse const&) = default;
      SetMotionModeResponse& operator = (SetMotionModeResponse const&) = default;
      SetMotionModeResponse(SetMotionModeResponse&&) = default;
      SetMotionModeResponse& operator = (SetMotionModeResponse&&) = default;

      /**
       * \brief Get the actuator CAN ID echoed in the response (Byte 0)
       * \return The CAN ID of the device
       */
      [[nodiscard]]
      std::uint8_t getEchoCanId() const noexcept {
        return data_[0];
      }

      /**
       * \brief Get the Desired Position (p_des) echoed by the motor
       * Parsed from Bytes 1 and 2
       * \return Position in radians [-12.5, 12.5]
       */
      [[nodiscard]]
      float getPosition() const noexcept {
        // Combine Byte 1 (High) and Byte 2 (Low)
        std::uint16_t const raw_value = (static_cast<std::uint16_t>(data_[1]) << 8) | data_[2];
        return motion_mode::reply_position.fromRaw(raw_value);
      }

      /**
       * \brief Get the Desired Velocity (v_des) echoed by the motor
       * Parsed from Byte 3 and Byte 4 (High Nibble)
       * \return Velocity in rad/s [-45.0, 45.0]
       */
      [[nodiscard]]
      float getVelocity() const noexcept {
        // Byte 3 is the upper 8 bits
        // Byte 4 (upper 4 bits) is the lower 4 bits of value
        std::uint16_t const raw_value = (static_cast<std::uint16_t>(data_[3]) << 4) | (data_[4] >> 4);
        return motion_mode::reply_velocity.fromRaw(raw_value);
      }

      /**
       * \brief Get the Feedforward Torque (t_ff) echoed by the motor
       * Parsed from Byte 4 (Low Nibble) and Byte 5
       * \return Normalized Torque [-1.0, 1.0]
       */
      [[nodiscard]]
      float getNormalizedTorque() const noexcept {
        // Byte 4 (lower 4 bits) is the upper 4 bits of value
        // Byte 5 is the lower 8 bits of value
        std::uint16_t const raw_value = (static_cast<std::uint16_t>(data_[4] & 0x0F) << 8) | data_[5];
        return motion_mode::reply_normalized_torque.fromRaw(raw_value);
      }
  };

}

#endif // MYACTUATOR_RMD__PROTOCOL__MOTION_CONTROL_RESPONSE