# FIXME: workaround to overcome upstream breaking changes.
set(ALLOW_DEVICE_PARAM_PARSER_GENERATION ON CACHE BOOL "Allow YARP to (re)build device param parsers")

# deprecated, see https://github.com/roboticslab-uc3m/yarp-devices/issues/265
# add_subdirectory(LeapMotionSensor)
add_subdirectory(SpaceNavigator)
add_subdirectory(Wiimote)
add_subdirectory(XTrainer)
