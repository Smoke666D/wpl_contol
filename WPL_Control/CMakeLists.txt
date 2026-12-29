cmake_minimum_required(VERSION 3.20.0)

set(VEHICLE "8wd" CACHE STRING "Target vehicle: wpl or 8wd")

if(VEHICLE STREQUAL "8wd")
	set(EXTRA_CONF_FILE "${CMAKE_CURRENT_SOURCE_DIR}/variants/8wd.conf")
	set(DTC_OVERLAY_FILE "${CMAKE_CURRENT_SOURCE_DIR}/variants/8wd.overlay")
elseif(VEHICLE STREQUAL "wpl")
	set(EXTRA_CONF_FILE "${CMAKE_CURRENT_SOURCE_DIR}/variants/wpl.conf")
	set(DTC_OVERLAY_FILE "${CMAKE_CURRENT_SOURCE_DIR}/variants/wpl.overlay")
else()
	message(FATAL_ERROR "Unknown VEHICLE='${VEHICLE}'. Use 'wpl' or '8wd'")
endif()

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(wpl_rc)

target_sources(app PRIVATE
	src/main.c
	src/radio.c
	src/battery.c
)

target_sources_ifdef(CONFIG_VEHICLE_WPL app PRIVATE
	src/chassis_wpl.c
	src/motor.c
	src/servo.c
)

target_sources_ifdef(CONFIG_VEHICLE_8WD app PRIVATE
	src/chassis_8wd.c
	src/quad_motor.c
)