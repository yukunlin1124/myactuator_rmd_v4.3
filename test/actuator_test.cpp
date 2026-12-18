/**
 * \file actuator_test.cpp
 * \mainpage
 *    Test the communication between the actuator class and the actuator mock
 * \author
 *    Tobit Flatscher (github.com/2b-t)
*/

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include "myactuator_rmd/protocol/responses.hpp"
#include "mock/actuator_actuator_mock_test.hpp"


namespace myactuator_rmd {
  namespace test {

    TEST_F(ActuatorActuatorMockTest, getVersionDate) {
      myactuator_rmd::GetVersionDateResponse const response {{0xB2, 0x00, 0x00, 0x00, 0x2E, 0x89, 0x34, 0x01}};
      EXPECT_CALL(actuator_mock_, getVersionDate).WillOnce(::testing::Return(response));
      auto const version {actuator_.getVersionDate()};
      EXPECT_EQ(version, 20220206);
    }

    // shutdownAllMotors() puts the manual's motors-off broadcast (section 3.2, p.149) on the bus:
    // "0x280: 80 00 00 00 00 00 00 00"
    TEST_F(ActuatorActuatorMockTest, shutdownAllMotorsBroadcastsManualFrame) {
      EXPECT_CALL(actuator_mock_, receiveMultiMotorRequest(
        ::testing::ElementsAre(0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00))).Times(1);
      actuator_.shutdownAllMotors();
    }

  }
}
