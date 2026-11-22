#include <dynamixel_sdk_interface/dynamixel_sdk_interface.hpp>

#include <cmath>
#include <stdexcept>
#include <string>

#define CHECK(condition) do { if(!(condition)) throw std::runtime_error(#condition); } while(false)

int main()
{
    using Item = DXL_CONTROL_ITEM;
    using Family = DXL_MODEL_FAMILY;
    using Mode = DXL_OPERATING_MODE;

    const struct
    {
        uint16_t number;
        const char* name;
        Family family;
    } expected[] = {
        {350, "XL-320", Family::XL320},
        {1060, "XL430-W250-T", Family::XX_LOAD},
        {1070, "XC430-W150-T / XC430-T150BB-T", Family::XX_LOAD},
        {1080, "XC430-W240-T / XC430-T240BB-T", Family::XX_LOAD},
        {1090, "2XL430-W250-T", Family::XX_LOAD},
        {1160, "2XC430-W250-T", Family::XX_LOAD},
        {1190, "XL330-M077-T", Family::XX},
        {1200, "XL330-M288-T", Family::XX},
        {1210, "XC330-T181-T", Family::XX},
        {1220, "XC330-T288-T", Family::XX},
        {1230, "XC330-M181-T", Family::XX},
        {1240, "XC330-M288-T", Family::XX},
    };

    const uint8_t id = 1;
    constexpr double pi = 3.14159265358979323846;
    DYNAMIXEL_SDK_INTERFACE interface("", 1000000);
    for(const auto& model : expected)
    {
        DXL_DEVICE_INFO info;
        CHECK(DYNAMIXEL_SDK_INTERFACE::makeDeviceInfoForModelNumber(model.number, info));
        CHECK(info.model_number == model.number);
        CHECK(info.model_name == model.name);
        CHECK(info.family == model.family && info.family_configured);
        interface.setDeviceInfo(id, info);

        const bool supports_current = model.family == Family::XX;
        const bool is_xl320 = model.family == Family::XL320;
        CHECK(interface.supportsOperatingMode(id, Mode::CURRENT_CONTROL_MODE) == supports_current);
        CHECK(interface.supportsOperatingMode(id, Mode::CURRENT_POSITION_MODE) == supports_current);
        CHECK(interface.supportsOperatingMode(id, Mode::VELOCITY_CONTROL_MODE));
        CHECK(interface.supportsOperatingMode(id, Mode::POSITION_CONTROL_MODE));
        CHECK(interface.supportsOperatingMode(id, Mode::EXTENDED_POSITION_MODE) == !is_xl320);
        CHECK(interface.supportsOperatingMode(id, Mode::PWM_CONTROL_MODE) == !is_xl320);
        CHECK(!interface.supportsControlItem(id, Item::ACCELERATION_LIMIT));
        CHECK(interface.supportsControlItem(id, Item::PRESENT_CURRENT) == supports_current);
        CHECK(interface.isControlItemWritable(id, Item::CURRENT_LIMIT) == supports_current);
        CHECK(interface.isControlItemWritable(id, Item::GOAL_CURRENT) == supports_current);

        DXL_REGISTER_INFO reg;
        CHECK(interface.getRegisterInfoForDevice(id, Item::GOAL_POSITION, reg));
        CHECK(reg.address == (is_xl320 ? 30 : 116));
        CHECK(reg.size == (is_xl320 ? 2 : 4));
        CHECK(reg.writable && reg.is_signed == !is_xl320);
        CHECK(interface.getRegisterInfoForDevice(id, Item::PRESENT_POSITION, reg));
        CHECK(reg.address == (is_xl320 ? 37 : 132));
        CHECK(reg.size == (is_xl320 ? 2 : 4) && !reg.writable);
        CHECK(interface.getRegisterInfoForDevice(id, Item::PRESENT_LOAD, reg) == !supports_current);
        if(!supports_current)
        {
            CHECK(reg.address == (is_xl320 ? 41 : 126));
            CHECK(reg.size == 2 && reg.is_signed && !reg.writable);
            CHECK(!interface.writeControlItem(id, Item::GOAL_CURRENT, 1));
            CHECK(interface.getLastResult().status == DXL_INTERFACE_STATUS::UNSUPPORTED);
        }

        double ampere = 0;
        CHECK(interface.rawCurrentToAmpere(id, -125, ampere) == supports_current);
        CHECK(!supports_current || std::abs(ampere + 0.125) < 1e-12);
        if(is_xl320)
        {
            int32_t raw = 0;
            double radians = 0;
            CHECK(interface.radiansToRawPosition(id, 150.0 * pi / 180.0, raw));
            CHECK(raw == 512);
            CHECK(!interface.rawVelocityToRadiansPerSecond(id, 100, radians));
            CHECK(interface.getRegisterInfoForDevice(id, Item::MOVING_SPEED, reg));
            CHECK(reg.address == 32 && reg.size == 2 && reg.is_signed && reg.writable);
            CHECK(!interface.writeControlItem(id, Item::MOVING_SPEED, -1024));
            CHECK(interface.getLastResult().status == DXL_INTERFACE_STATUS::INVALID_ARGUMENT);
            CHECK(!interface.writeControlItem(id, Item::GOAL_POSITION, 1024));
            CHECK(interface.getLastResult().status == DXL_INTERFACE_STATUS::INVALID_ARGUMENT);
        }
        else
        {
            CHECK(info.position_resolution == 4096.0);
            CHECK(info.velocity_unit_rpm == 0.229 && info.profile_velocity_unit_rpm == 0.229);
        }
    }

    DXL_REGISTER_INFO shared;
    CHECK(interface.getRegisterInfo(Family::XX, Item::ACCELERATION_LIMIT, shared));
    CHECK(shared.address == 40);
    DXL_DEVICE_INFO unknown;
    CHECK(!DYNAMIXEL_SDK_INTERFACE::makeDeviceInfoForModelNumber(65534, unknown));
}
