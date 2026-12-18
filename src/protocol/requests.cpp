#include "myactuator_rmd/protocol/requests.hpp"
#include "myactuator_rmd/protocol/motion_control_request.hpp"  // New motion control method for protocol v4.3

#include <chrono>
#include <cstdint>
#include <cstring>
#include <string>

#include "myactuator_rmd/actuator_state/acceleration_type.hpp"
#include "myactuator_rmd/actuator_state/can_baud_rate.hpp"
#include "myactuator_rmd/protocol/single_motor_message.hpp"
#include "myactuator_rmd/exceptions.hpp"


namespace myactuator_rmd {

  bool CanIdRequest::isWrite() const noexcept {
    return (getAs<std::uint8_t>(2) == 0) ? true : false;
  }

  GetCanIdRequest::GetCanIdRequest()
  : CanIdRequest{}  {
    setAt(static_cast<std::uint8_t>(1), 2);
    return;
  }

  SetCanIdRequest::SetCanIdRequest(std::uint16_t const can_id)
  : CanIdRequest{}  {
    setAt(static_cast<std::uint8_t>(0), 2);
    setAt(static_cast<std::uint8_t>(can_id), 6);
    return;
  }

  std::uint16_t SetCanIdRequest::getCanId() const noexcept {
    return static_cast<std::uint16_t>(getAs<std::uint8_t>(7));
  }

  SetAccelerationRequest::SetAccelerationRequest(std::uint32_t const acceleration, AccelerationType const mode)
  : SingleMotorRequest{} {
    if ((acceleration != 0) && ((acceleration < 100) || (acceleration > 60000))) {
      throw ValueRangeException("Acceleration value '" + std::to_string(acceleration) + "' out of range [100, 60000]");
    }
    auto const acceleration_type {static_cast<std::uint8_t>(mode)};
    setAt(acceleration_type, 1);
    setAt(acceleration, 4);
    return;
  }

  std::uint32_t SetAccelerationRequest::getAcceleration() const noexcept {
    return getAs<std::uint32_t>(4);
  }

  AccelerationType SetAccelerationRequest::getMode() const noexcept {
    return static_cast<AccelerationType>(getAs<std::uint8_t>(1));
  }

  SetCanBaudRateRequest::SetCanBaudRateRequest(CanBaudRate const baud_rate)
  : SingleMotorRequest{} {
    setAt(static_cast<std::uint8_t>(baud_rate), 7);
    return;
  }

  CanBaudRate SetCanBaudRateRequest::getBaudRate() const noexcept {
    return static_cast<CanBaudRate>(getAs<std::uint8_t>(7));
  }

  SetEncoderZeroRequest::SetEncoderZeroRequest(std::int32_t const encoder_offset)
  : SingleMotorRequest{} {
    setAt(encoder_offset, 4);
    return;
  }

  std::int32_t SetEncoderZeroRequest::getEncoderZero() const noexcept {
    return getAs<std::int32_t>(4);
  }

  SetPositionAbsoluteRequest::SetPositionAbsoluteRequest(float const position, float const max_speed)
  : SingleMotorRequest{} {
    auto const v {static_cast<std::uint16_t>(max_speed)};
    auto const pos {static_cast<std::int32_t>(position*100.0f)};
    setAt(v, 2);
    setAt(pos, 4);
    return;
  }

  float SetPositionAbsoluteRequest::getMaxSpeed() const noexcept {
    return static_cast<float>(getAs<std::uint16_t>(2));
  }

  float SetPositionAbsoluteRequest::getPosition() const noexcept {
    return static_cast<float>(getAs<std::int32_t>(4)/100.0f);
  }

  SetTorqueRequest::SetTorqueRequest(float const current)
  : SingleMotorRequest{} {
    auto const c {static_cast<std::int16_t>(current/0.01f)};
    setAt(c, 4);
    return;
  }

  float SetTorqueRequest::getTorqueCurrent() const noexcept {
    return static_cast<float>(getAs<std::int16_t>(4))*0.01f;
  }

  SetTimeoutRequest::SetTimeoutRequest(std::chrono::milliseconds const& timeout) {
    setAt(static_cast<std::uint32_t>(timeout.count()), 4);
    return;
  }

  std::chrono::milliseconds SetTimeoutRequest::getTimeout() const noexcept {
    std::chrono::milliseconds const timeout {getAs<std::uint32_t>(4)};
    return timeout;
  }

  SetVelocityRequest::SetVelocityRequest(float const speed)
  : SingleMotorRequest{} {
    auto const s {static_cast<std::int32_t>(speed*100.0f)};
    setAt(s, 4);
    return;
  }

  float SetVelocityRequest::getSpeed() const noexcept {
    return static_cast<float>(getAs<std::int32_t>(4))/100.0f;
  }


  SetMotionModeRequest::SetMotionModeRequest(float const p_des, float const v_des, float const kp, float const kd, float const t_ff)
  : Message{} {
    std::uint16_t const p_int {motion_mode::position.toRaw(p_des)};
    std::uint16_t const v_int {motion_mode::velocity.toRaw(v_des)};
    std::uint16_t const kp_int {motion_mode::kp.toRaw(kp)};
    std::uint16_t const kd_int {motion_mode::kd.toRaw(kd)};
    std::uint16_t const t_int {motion_mode::feedforward_torque.toRaw(t_ff)};

    // 12-bit values cross byte boundaries, so they are packed by bit shifting instead of setAt()
    data_[0] = static_cast<std::uint8_t>(p_int >> 8);
    data_[1] = static_cast<std::uint8_t>(p_int & 0xFF);
    data_[2] = static_cast<std::uint8_t>(v_int >> 4);
    data_[3] = static_cast<std::uint8_t>(((v_int & 0xF) << 4) | (kp_int >> 8));
    data_[4] = static_cast<std::uint8_t>(kp_int & 0xFF);
    data_[5] = static_cast<std::uint8_t>(kd_int >> 4);
    data_[6] = static_cast<std::uint8_t>(((kd_int & 0xF) << 4) | (t_int >> 8));
    data_[7] = static_cast<std::uint8_t>(t_int & 0xFF);
    return;
  }

  std::uint16_t SetMotionModeRequest::getRawPosition() const noexcept {
    return static_cast<std::uint16_t>((data_[0] << 8) | data_[1]);
  }

  std::uint16_t SetMotionModeRequest::getRawVelocity() const noexcept {
    return static_cast<std::uint16_t>((data_[2] << 4) | (data_[3] >> 4));
  }

  std::uint16_t SetMotionModeRequest::getRawKp() const noexcept {
    return static_cast<std::uint16_t>(((data_[3] & 0xF) << 8) | data_[4]);
  }

  std::uint16_t SetMotionModeRequest::getRawKd() const noexcept {
    return static_cast<std::uint16_t>((data_[5] << 4) | (data_[6] >> 4));
  }

  std::uint16_t SetMotionModeRequest::getRawFeedforwardTorque() const noexcept {
    return static_cast<std::uint16_t>(((data_[6] & 0xF) << 8) | data_[7]);
  }

  float SetMotionModeRequest::getPosition() const noexcept {
    return motion_mode::position.fromRaw(getRawPosition());
  }

  float SetMotionModeRequest::getVelocity() const noexcept {
    return motion_mode::velocity.fromRaw(getRawVelocity());
  }

  float SetMotionModeRequest::getKp() const noexcept {
    return motion_mode::kp.fromRaw(getRawKp());
  }

  float SetMotionModeRequest::getKd() const noexcept {
    return motion_mode::kd.fromRaw(getRawKd());
  }

  float SetMotionModeRequest::getFeedforwardTorque() const noexcept {
    return motion_mode::feedforward_torque.fromRaw(getRawFeedforwardTorque());
  }
}
