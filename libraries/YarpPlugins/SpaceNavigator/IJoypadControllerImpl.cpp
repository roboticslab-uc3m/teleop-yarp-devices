// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "SpaceNavigator.hpp"

#include <cmath> // std::abs, std::copysign

#include <algorithm> // std::clamp

#include <yarp/os/LogStream.h>

#include "LogComponent.hpp"

// -----------------------------------------------------------------------------

namespace
{
    double normalize(double value, double deadband)
    {
        static constexpr auto RANGE = 1.0;

        if (std::abs(value) <= deadband)
        {
            return 0.0;
        }
        else
        {
            const double slope = RANGE / (RANGE - deadband);
            const double clamped = std::clamp(value, -RANGE, RANGE);
            return slope * std::copysign(std::abs(clamped) - deadband, value);
        }
    }
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue SpaceNavigator::getAxisCount(std::size_t & axis_count)
{
    axis_count = 6;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue SpaceNavigator::getButtonCount(std::size_t & button_count)
{
    button_count = 2; // button1 and button2
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue SpaceNavigator::getTrackballCount(std::size_t & trackball_count)
{
    trackball_count = 0;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue SpaceNavigator::getHatCount(std::size_t & hat_count)
{
    hat_count = 0;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue SpaceNavigator::getTouchSurfaceCount(std::size_t & touch_count)
{
    touch_count = 0;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue SpaceNavigator::getStickCount(std::size_t & stick_count)
{
    stick_count = 0;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue SpaceNavigator::getButton(std::size_t button_id, double & value)
{
    switch (button_id)
    {
    case 0:
    {
        std::lock_guard lock(mtx);
        value = button1;
        return yarp::dev::ReturnValue_ok;
    }
    case 1:
    {
        std::lock_guard lock(mtx);
        value = button2;
        return yarp::dev::ReturnValue_ok;
    }
    default:
        yCError(SPNAV) << "Invalid button ID:" << button_id;
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue SpaceNavigator::getTrackball(std::size_t trackball_id, yarp::dev::TrackballData & value)
{
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue SpaceNavigator::getHat(std::size_t hat_id, unsigned char & value)
{
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue SpaceNavigator::getAxis(std::size_t axis_id, double & value)
{
    std::lock_guard lock(mtx);

    switch (axis_id)
    {
    case 0:
        value = normalize(dx / m_fullScaleX, deadband);
        break;
    case 1:
        value = normalize(dy / m_fullScaleY, deadband);
        break;
    case 2:
        value = normalize(dz / m_fullScaleZ, deadband);
        break;
    case 3:
        value = normalize(drx / m_fullScaleRX, deadband);
        break;
    case 4:
        value = normalize(dry / m_fullScaleRY, deadband);
        break;
    case 5:
        value = normalize(drz / m_fullScaleRZ, deadband);
        break;
    default:
        yCError(SPNAV) << "Invalid axis ID:" << axis_id;
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue SpaceNavigator::getAllAxes(std::vector<double> & values)
{
    std::lock_guard lock(mtx);

    values = {
        normalize(dx / m_fullScaleX, deadband),
        normalize(dy / m_fullScaleY, deadband),
        normalize(dz / m_fullScaleZ, deadband),
        normalize(drx / m_fullScaleRX, deadband),
        normalize(dry / m_fullScaleRY, deadband),
        normalize(drz / m_fullScaleRZ, deadband)
    };

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue SpaceNavigator::getStick(std::size_t stick_id, yarp::dev::StickData & value, yarp::dev::IJoypadController::JoypadCtrl_coordinateMode coordinate_mode)
{
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue SpaceNavigator::getTouch(std::size_t touch_id, std::vector<yarp::dev::TouchData> & value)
{
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------
