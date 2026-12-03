cmake_minimum_required(VERSION 3.16)
project(ClockEmulator CXX)

# Builds the clock's real pattern code for a PC. See README.md.

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

find_package(SDL2 REQUIRED)

set(FIRMWARE ${CMAKE_CURRENT_SOURCE_DIR}/..)
set(FASTLED ${CMAKE_CURRENT_SOURCE_DIR}/lib/FastLED)
set(GFX ${CMAKE_CURRENT_SOURCE_DIR}/lib/Adafruit_GFX)

# Every background pattern, so new ones are picked up automatically.
file(GLOB PATTERN_SOURCES CONFIGURE_DEPENDS ${FIRMWARE}/src/patterns/*.cpp)
file(GLOB FASTLED_SOURCES ${FASTLED}/*.cpp)

add_executable(clock-emulator
  main.cpp
  shim/Arduino.cpp
  shim/PxMatrix.cpp

  # Firmware code, shared as-is with the ESP32 build.
  ${FIRMWARE}/src/ClockMask.cpp
  ${FIRMWARE}/src/DigitTheme.cpp
  ${FIRMWARE}/src/Effects.cpp
  ${FIRMWARE}/src/MaskedDisplay.cpp
  ${FIRMWARE}/src/MatrixMath.cpp
  ${FIRMWARE}/src/Palette.cpp
  ${PATTERN_SOURCES}

  ${GFX}/Adafruit_GFX.cpp
  ${FASTLED_SOURCES}
)

# shim/ comes first so its Arduino.h, PxMatrix.h and ezTime.h stand in for
# the real ones.
target_include_directories(clock-emulator PRIVATE
  shim
  ${FIRMWARE}/include
  ${FIRMWARE}/src
  ${GFX}
  ${FASTLED}
)

target_compile_definitions(clock-emulator PRIVATE ARDUINO=100)
target_link_libraries(clock-emulator PRIVATE SDL2::SDL2)

# The vendored FastLED port is old and noisy; keep its warnings out of the way.
set_source_files_properties(${FASTLED_SOURCES} PROPERTIES COMPILE_OPTIONS "-w")
