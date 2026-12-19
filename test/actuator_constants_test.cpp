/**
 * \file actuator_constants_test.cpp
 * \mainpage
 *    Test the datasheet constants of D1's arm actuators, the X4-36L and the X4-10L
*/

#include <gtest/gtest.h>

#include "myactuator_rmd/actuator_constants.hpp"


namespace myactuator_rmd {
  namespace test {

    // Datasheet values (D1 #53). The rotor inertias give the armature training uses:
    // 232.1 gcm2 * 36^2 = 0.03008 kgm2 and 220 gcm2 * 12.5^2 = 0.00344 kgm2.
    TEST(ActuatorConstantsTest, x4_36lDatasheet) {
      EXPECT_FLOAT_EQ(X4_36L::max_torque, 30.0f);
      EXPECT_FLOAT_EQ(X4_36L::rated_torque, 10.5f);
      EXPECT_FLOAT_EQ(X4_36L::rated_speed, 83.0f);
      EXPECT_FLOAT_EQ(X4_36L::reducer_ratio, 36.0f);
      EXPECT_FLOAT_EQ(X4_36L::rotor_inertia, 232.1f);
    }

    TEST(ActuatorConstantsTest, x4_10lDatasheet) {
      EXPECT_FLOAT_EQ(X4_10L::max_torque, 11.0f);
      EXPECT_FLOAT_EQ(X4_10L::rated_torque, 4.0f);
      EXPECT_FLOAT_EQ(X4_10L::rated_speed, 238.0f);
      EXPECT_FLOAT_EQ(X4_10L::reducer_ratio, 12.5f);
      EXPECT_FLOAT_EQ(X4_10L::rotor_inertia, 220.0f);
    }

    // The armature (rotor inertia on the output side) these values give, in kgm2.
    TEST(ActuatorConstantsTest, armatureMatchesTraining) {
      EXPECT_NEAR(X4_36L::rotor_inertia * 1e-7 * X4_36L::reducer_ratio * X4_36L::reducer_ratio, 0.03008, 1e-5);
      EXPECT_NEAR(X4_10L::rotor_inertia * 1e-7 * X4_10L::reducer_ratio * X4_10L::reducer_ratio, 0.00344, 1e-5);
    }

  }
}
