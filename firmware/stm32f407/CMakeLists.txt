cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME axishub)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

target_sources(${CMAKE_PROJECT_NAME} PRIVATE BSP/LCD/lcd.c BSP/Touch/board_touch.c App/arm.c App/view.c App/drive.c)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE BSP/LCD BSP/Touch App)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/STM32F407xx_FLASH.ld"
)

set(FIRMWARE_NAME ${CMAKE_PROJECT_NAME})

# Export a raw flash image alongside the ELF.
set(FIRMWARE_BIN "${CMAKE_CURRENT_BINARY_DIR}/${FIRMWARE_NAME}.bin")
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND "${CMAKE_OBJCOPY}" -O binary
            "$<TARGET_FILE:${CMAKE_PROJECT_NAME}>" "${FIRMWARE_BIN}"
    BYPRODUCTS "${FIRMWARE_BIN}"
    COMMENT "Generating ${FIRMWARE_NAME}.bin"
    VERBATIM
)




file(GLOB_RECURSE lvgl_sources CONFIGURE_DEPENDS Middlewares/lvgl/src/*.c)
target_sources(axishub PRIVATE ${lvgl_sources})
target_include_directories(axishub PRIVATE Middlewares/lvgl)
target_compile_definitions(axishub PRIVATE LV_CONF_INCLUDE_SIMPLE)

set_source_files_properties(App/view.c PROPERTIES COMPILE_OPTIONS "-O3;-fno-math-errno")
