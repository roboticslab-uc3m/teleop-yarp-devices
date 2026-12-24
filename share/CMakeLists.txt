if(ENABLE_SpaceNavigator)
    yarp_install(FILES applications/spaceNavigator.xml
                 DESTINATION ${TELEOP-YARP-DEVICES_APPLICATIONS_INSTALL_DIR})
endif()

if(ENABLE_XTrainer)
    yarp_install(FILES applications/xtrainer.xml
                 DESTINATION ${TELEOP-YARP-DEVICES_APPLICATIONS_INSTALL_DIR})

    yarp_install(DIRECTORY contexts/
                 DESTINATION ${TELEOP-YARP-DEVICES_CONTEXTS_INSTALL_DIR})

    yarp_install(DIRECTORY robots/xtrainer
                 DESTINATION ${TELEOP-YARP-DEVICES_ROBOTS_INSTALL_DIR})
endif()

yarp_install(DIRECTORY contexts/yarpmanager
             DESTINATION ${TELEOP-YARP-DEVICES_CONTEXTS_INSTALL_DIR})
