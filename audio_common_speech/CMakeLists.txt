cmake_minimum_required(VERSION 3.10)
project(audio_common_speech)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(audio_common REQUIRED)
find_package(audio_common_msgs REQUIRED)
find_package(audio_common_dsp REQUIRED)
# PocketSphinx 0.8 ships pocketsphinx/pocketsphinx.h and depends on sphinxbase,
# while PocketSphinx 5.x ships pocketsphinx.h and includes sphinxbase itself.
find_path(POCKETSPHINX_LEGACY_INCLUDE_DIR pocketsphinx/pocketsphinx.h)
find_path(POCKETSPHINX_INCLUDE_DIR pocketsphinx.h)
find_library(POCKETSPHINX_LIBRARY pocketsphinx)
if(POCKETSPHINX_LEGACY_INCLUDE_DIR)
  set(POCKETSPHINX_INCLUDE_DIR ${POCKETSPHINX_LEGACY_INCLUDE_DIR})
  find_path(SPHINXBASE_INCLUDE_DIR sphinxbase/cmd_ln.h)
  find_library(SPHINXBASE_LIBRARY sphinxbase)
elseif(POCKETSPHINX_INCLUDE_DIR)
  set(POCKETSPHINX_USE_V5 TRUE)
endif()
if(NOT POCKETSPHINX_INCLUDE_DIR OR NOT POCKETSPHINX_LIBRARY OR
   (NOT POCKETSPHINX_USE_V5 AND
    (NOT SPHINXBASE_INCLUDE_DIR OR NOT SPHINXBASE_LIBRARY)))
  message(FATAL_ERROR
    "PocketSphinx development files not found. Install libpocketsphinx-dev "
    "and libsphinxbase-dev (only required with PocketSphinx 0.8).")
endif()

include_directories(include)

# tts node
add_executable(tts_node
  src/audio_common_speech/tts_node.cpp
  src/tts_main.cpp
)
target_include_directories(tts_node PRIVATE ${audio_common_INCLUDE_DIRS})
target_link_libraries(tts_node
  ${audio_common_LIBRARIES}
  ${audio_common_msgs_TARGETS}
  audio_common_dsp::audio_common_dsp
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
)
install(TARGETS
  tts_node
  DESTINATION lib/${PROJECT_NAME}
)

# stt node
add_executable(stt_node
  src/audio_common_speech/stt_node.cpp
  src/stt_main.cpp
)
target_include_directories(stt_node PRIVATE
  ${POCKETSPHINX_INCLUDE_DIR}
  ${POCKETSPHINX_INCLUDE_DIR}/pocketsphinx
  ${SPHINXBASE_INCLUDE_DIR}
)
target_link_libraries(stt_node
  ${audio_common_msgs_TARGETS}
  audio_common_dsp::audio_common_dsp
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${POCKETSPHINX_LIBRARY}
  ${SPHINXBASE_LIBRARY}
)
if(POCKETSPHINX_USE_V5)
  target_compile_definitions(stt_node PRIVATE
    AUDIO_COMMON_SPEECH_POCKETSPHINX5)
endif()
install(TARGETS
  stt_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_clang_format REQUIRED)
  ament_clang_format(CONFIG_FILE .clang-format)
endif()

ament_package()
