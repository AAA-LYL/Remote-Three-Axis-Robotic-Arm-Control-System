cmake_minimum_required(VERSION 3.16)
project(robote VERSION 0.1 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 以下两行是关键：确保 Qt 的 MOC 和 RCC 自动处理
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

find_package(Qt6 REQUIRED COMPONENTS Quick QuickControls2 Network)

qt_add_executable(approbote
    main.cpp
    backend.cpp
    backend.h
    udp.cpp
    udp.h
    qml.qrc
)

target_link_libraries(approbote PRIVATE
    Qt6::Quick
    Qt6::QuickControls2
    Qt6::Network
)

set_target_properties(approbote PROPERTIES
    MACOSX_BUNDLE TRUE
    WIN32_EXECUTABLE TRUE
    MACOSX_BUNDLE_BUNDLE_VERSION ${PROJECT_VERSION}
    MACOSX_BUNDLE_SHORT_VERSION_STRING ${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}
)

install(TARGETS approbote
    BUNDLE DESTINATION .
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)