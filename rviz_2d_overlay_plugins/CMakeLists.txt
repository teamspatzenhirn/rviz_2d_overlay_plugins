cmake_minimum_required(VERSION 3.8)
project(rviz_2d_overlay_plugins)

# find dependencies
find_package(ament_cmake REQUIRED)

find_package(rviz_2d_overlay_msgs REQUIRED)

find_package(Qt6 QUIET COMPONENTS Widgets)
if (NOT Qt6_FOUND)
    find_package(Qt5 QUIET COMPONENTS Widgets)
	if (NOT Qt5_FOUND)
		message( FATAL_ERROR "Neither QT6 nor QT5 was found!" )
	endif()
    set(qt_widgets_target Qt5::Widgets)
else()
    set(qt_widgets_target Qt6::Widgets)
endif()

find_package(rviz_common REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(rviz_ogre_vendor REQUIRED)
find_package(std_msgs REQUIRED)

# Older OGRE versions (including Humble's) cannot register custom overlays.
include(CheckCXXSourceCompiles)
include(CMakePushCheckState)
cmake_push_check_state(RESET)
set(CMAKE_REQUIRED_LIBRARIES rviz_ogre_vendor::OgreOverlay)
check_cxx_source_compiles("
    #include <Overlay/OgreOverlay.h>
    #include <Overlay/OgreOverlayManager.h>
    class CustomOverlay : public Ogre::Overlay {
        void _findVisibleObjects(Ogre::Camera *, Ogre::RenderQueue *, Ogre::Viewport *) override {}
    };
    int main() {
        Ogre::OverlayManager::getSingleton().addOverlay(nullptr);
        return 0;
    }
" RVIZ_2D_OVERLAY_HAS_CUSTOM_OVERLAYS)
cmake_pop_check_state()

set(CMAKE_AUTOMOC ON)

set(
        display_source_files
        src/overlay_text_display.cpp
        src/overlay_utils.cpp
        src/pie_chart_display.cpp
        include/rviz_2d_overlay_plugins/overlay_text_display.hpp
        include/rviz_2d_overlay_plugins/pie_chart_display.h
)

add_executable(string_to_overlay_text src/string_to_overlay_text.cpp)
target_link_libraries(string_to_overlay_text
        rclcpp::rclcpp
        ${std_msgs_TARGETS}
        ${rviz_2d_overlay_msgs_TARGETS}
)

add_library(
        ${PROJECT_NAME} SHARED
        ${display_source_files}
)

set_property(TARGET ${PROJECT_NAME} PROPERTY CXX_STANDARD 17)
target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)

target_include_directories(
        ${PROJECT_NAME} PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
        ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(
        ${PROJECT_NAME} PUBLIC
        rviz_ogre_vendor::OgreMain
        rviz_ogre_vendor::OgreOverlay
        rviz_common::rviz_common
        rviz_rendering::rviz_rendering
        ${qt_widgets_target}
        ${std_msgs_TARGETS}
        ${rviz_2d_overlay_msgs_TARGETS}
)

# Causes the visibility macros to use dllexport rather than dllimport,
# which is appropriate when building the dll but not consuming it.
target_compile_definitions(${PROJECT_NAME} PRIVATE "${PROJECT_NAME}_BUILDING_LIBRARY")
if(RVIZ_2D_OVERLAY_HAS_CUSTOM_OVERLAYS)
    target_compile_definitions(${PROJECT_NAME} PRIVATE RVIZ_2D_OVERLAY_HAS_CUSTOM_OVERLAYS)
endif()

# prevent pluginlib from using boost
target_compile_definitions(${PROJECT_NAME} PUBLIC "PLUGINLIB__DISABLE_BOOST_FUNCTIONS")

pluginlib_export_plugin_description_file(rviz_common plugins_description.xml)

ament_export_include_directories(include)
ament_export_targets(${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
        rviz_2d_overlay_msgs
        rviz_common
        rviz_ogre_vendor
        rviz_rendering
        std_msgs
)

install(
        TARGETS ${PROJECT_NAME}
        EXPORT ${PROJECT_NAME}
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
        INCLUDES DESTINATION include
)

install(
        DIRECTORY include/
        DESTINATION include
)

install(
        TARGETS
        string_to_overlay_text
        DESTINATION lib/${PROJECT_NAME}
)

ament_package(
        CONFIG_EXTRAS "rviz_2d_overlay_plugins-extras.cmake"
)
