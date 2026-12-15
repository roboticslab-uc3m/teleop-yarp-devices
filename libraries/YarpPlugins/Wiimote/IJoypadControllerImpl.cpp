// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "Wiimote.hpp"

#include <yarp/os/LogStream.h>

#include "LogComponent.hpp"

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue Wiimote::getAxisCount(std::size_t & axis_count)
{
    axis_count = 3;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue Wiimote::getButtonCount(std::size_t & button_count)
{
    button_count = 4;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue Wiimote::getTrackballCount(std::size_t & trackball_count)
{
    trackball_count = 0;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue Wiimote::getHatCount(std::size_t & hat_count)
{
    hat_count = 0;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue Wiimote::getTouchSurfaceCount(std::size_t & touch_count)
{
    touch_count = 0;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue Wiimote::getStickCount(std::size_t & stick_count)
{
    stick_count = 0;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue Wiimote::getButton(std::size_t button_id, double & value)
{
    if (button_id >= 4)
    {
        yCError(WII) << "Invalid button ID:" << button_id;
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    const auto eventData = dispatcherThread.getEventData();

    switch (button_id)
    {
    case 0:
        value = eventData.buttonA ? 1.0 : 0.0;
        break;
    case 1:
        value = eventData.buttonB ? 1.0 : 0.0;
        break;
    case 2:
        value = eventData.button1 ? 1.0 : 0.0;
        break;
    case 3:
        value = eventData.button2 ? 1.0 : 0.0;
        break;
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue Wiimote::getTrackball(std::size_t trackball_id, yarp::dev::TrackballData & value)
{
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue Wiimote::getHat(std::size_t hat_id, unsigned char & value)
{
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue Wiimote::getAxis(std::size_t axis_id, double & value)
{
    if (axis_id < 0 || axis_id >= 3)
    {
        yCError(WII) << "Invalid axis ID:" << axis_id;
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    const auto eventData = dispatcherThread.getEventData();

    const int * accel;
    const int * calibOne;
    const int * calibZero;

    switch (axis_id)
    {
    case 0: // X-axis
        accel = &eventData.accelX;
        calibOne = &m_calibOneX;
        calibZero = &m_calibZeroX;
        break;
    case 1: // Y-axis
        accel = &eventData.accelY;
        calibOne = &m_calibOneY;
        calibZero = &m_calibZeroY;
        break;
    case 2: // Z-axis
        accel = &eventData.accelZ;
        calibOne = &m_calibOneZ;
        calibZero = &m_calibZeroZ;
        break;
    }

    value = static_cast<double>(*accel - *calibZero) / static_cast<double>(*calibOne - *calibZero);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue Wiimote::getAllAxes(std::vector<double> & values)
{
    const auto eventData = dispatcherThread.getEventData();

    const auto accelX = &eventData.accelX;
    const auto calibOneX = &m_calibOneX;
    const auto calibZeroX = &m_calibZeroX;

    const auto accelY = &eventData.accelY;
    const auto calibOneY = &m_calibOneY;
    const auto calibZeroY = &m_calibZeroY;

    const auto accelZ = &eventData.accelZ;
    const auto calibOneZ = &m_calibOneZ;
    const auto calibZeroZ = &m_calibZeroZ;

    values = {
        static_cast<double>(*accelX - *calibZeroX) / static_cast<double>(*calibOneX - *calibZeroX),
        static_cast<double>(*accelY - *calibZeroY) / static_cast<double>(*calibOneY - *calibZeroY),
        static_cast<double>(*accelZ - *calibZeroZ) / static_cast<double>(*calibOneZ - *calibZeroZ)
    };

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue Wiimote::getStick(std::size_t stick_id, yarp::dev::StickData & value, yarp::dev::IJoypadController::JoypadCtrl_coordinateMode coordinate_mode)
{
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue Wiimote::getTouch(std::size_t touch_id, std::vector<yarp::dev::TouchData> & value)
{
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------
