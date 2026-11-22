#pragma once

#include <cstdint>

namespace DYNAMIXEL
{
namespace XL320
{
    constexpr uint16_t MODEL_NUMBER = 0;
    constexpr uint16_t FIRMWARE_VERSION = 2;
    constexpr uint16_t ID = 3;
    constexpr uint16_t BAUD_RATE = 4;
    constexpr uint16_t RETURN_DELAY_TIME = 5;
    constexpr uint16_t CW_ANGLE_LIMIT = 6;
    constexpr uint16_t CCW_ANGLE_LIMIT = 8;
    constexpr uint16_t CONTROL_MODE = 11;
    constexpr uint16_t TEMPERATURE_LIMIT = 12;
    constexpr uint16_t MIN_VOLTAGE_LIMIT = 13;
    constexpr uint16_t MAX_VOLTAGE_LIMIT = 14;
    constexpr uint16_t MAX_TORQUE = 15;
    constexpr uint16_t STATUS_RETURN_LEVEL = 17;
    constexpr uint16_t SHUTDOWN = 18;
    constexpr uint16_t TORQUE_ENABLE = 24;
    constexpr uint16_t LED = 25;
    constexpr uint16_t POSITION_D_GAIN = 27;
    constexpr uint16_t POSITION_I_GAIN = 28;
    constexpr uint16_t POSITION_P_GAIN = 29;
    constexpr uint16_t GOAL_POSITION = 30;
    constexpr uint16_t MOVING_SPEED = 32;
    constexpr uint16_t TORQUE_LIMIT = 35;
    constexpr uint16_t PRESENT_POSITION = 37;
    constexpr uint16_t PRESENT_SPEED = 39;
    constexpr uint16_t PRESENT_LOAD = 41;
    constexpr uint16_t PRESENT_VOLTAGE = 45;
    constexpr uint16_t PRESENT_TEMPERATURE = 46;
    constexpr uint16_t REGISTERED_INSTRUCTION = 47;
    constexpr uint16_t MOVING = 49;
    constexpr uint16_t HARDWARE_ERROR_STATUS = 50;

    constexpr uint16_t DIRECTION_BIT = 0x0400;
    constexpr uint16_t MAX_MAGNITUDE = 0x03FF;
    constexpr uint8_t JOINT_MODE = 2;
    constexpr uint8_t LED_RED = 1;
    constexpr uint8_t LED_GREEN = 2;
    constexpr uint8_t LED_BLUE = 4;
}
}
