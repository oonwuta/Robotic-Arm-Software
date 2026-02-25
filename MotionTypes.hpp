#ifndef __MOTIONTYPES_H__
#define __MOTIONTYPES_H__


struct HomeActuator {
  uint16_t cmd[6]; // duty for PWM or pos for bus
};

struct JointState
{
    float theta[4];
    float roll;
    float claw;
    float pitchused;
};

constexpr JointState JOINTHOME = {
    {
        0.0f,   // base
        112.1f,  // shoulder
        -89.0f,   // elbow
        -77.5f    // wrist
    },
    0.0f,
    90.0f
};

constexpr HomeActuator ACTHOME = {SERVO6_RESET_DUTY, SERVO5_RESET_DUTY, SERVO4_RESET_DUTY, SERVO3_RESET_DUTY, SERVO2_RESET_DUTY, SERVO1_RESET_DUTY}