/**
 * \file motion_control_request.hpp
 * \brief Request for the 0x400 Motion Control Command
 */

#ifndef MYACTUATOR_RMD__PROTOCOL__MOTION_CONTROL_REQUEST
#define MYACTUATOR_RMD__PROTOCOL__MOTION_CONTROL_REQUEST
#pragma once

#include <array>
#include <cstdint>

#include "myactuator_rmd/protocol/message.hpp"
#include "myactuator_rmd/protocol/motion_mode_ranges.hpp"

namespace myactuator_rmd {

  /**\class SetMotionModeRequest
   * \brief
   *    Request for the mixed motion control mode (Command 0x400).
   *    Fields (big-endian bit stream): p 16 bit, v 12 bit, kp 12 bit, kd 12 bit, t_ff 12 bit.
   *    Ranges: see motion_mode_ranges.hpp
  */
  class SetMotionModeRequest : public Message {
    public:
      /**\fn SetMotionModeRequest
       * \brief Class constructor; each value is clamped to its range
       * \param[in] p_des  Desired Position [-12.5, 12.5] (rad)
       * \param[in] v_des  Desired Velocity [-45.0, 45.0] (rad/s)
       * \param[in] kp     Position Gain    [0.0, 500.0]
       * \param[in] kd     Velocity Gain    [0.0, 5.0]
       * \param[in] t_ff   Feedforward Torque [-24.0, 24.0] (Nm)
      */
      SetMotionModeRequest(float const p_des, float const v_des, float const kp, float const kd, float const t_ff);

      /**\fn SetMotionModeRequest
       * \brief Class constructor from the 8 data bytes of a 0x400 frame
      */
      constexpr SetMotionModeRequest(std::array<std::uint8_t,8> const& data) noexcept
      : Message{data} {
        return;
      }

      SetMotionModeRequest() = delete;
      SetMotionModeRequest(SetMotionModeRequest const&) = default;
      SetMotionModeRequest& operator = (SetMotionModeRequest const&) = default;
      SetMotionModeRequest(SetMotionModeRequest&&) = default;
      SetMotionModeRequest& operator = (SetMotionModeRequest&&) = default;

      [[nodiscard]] std::uint16_t getRawPosition() const noexcept;
      [[nodiscard]] std::uint16_t getRawVelocity() const noexcept;
      [[nodiscard]] std::uint16_t getRawKp() const noexcept;
      [[nodiscard]] std::uint16_t getRawKd() const noexcept;
      [[nodiscard]] std::uint16_t getRawFeedforwardTorque() const noexcept;

      [[nodiscard]] float getPosition() const noexcept;            // rad
      [[nodiscard]] float getVelocity() const noexcept;            // rad/s
      [[nodiscard]] float getKp() const noexcept;
      [[nodiscard]] float getKd() const noexcept;
      [[nodiscard]] float getFeedforwardTorque() const noexcept;   // Nm
  };

}

#endif // MYACTUATOR_RMD__PROTOCOL__MOTION_CONTROL_REQUEST
