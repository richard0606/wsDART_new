cmake_minimum_required(VERSION 3.16)
project(hik_camera)

# V-13：没指定 BuildType 时默认 Release。以前 colcon build 不带 --cmake-args 时是空值，
# GCC 不加任何 -O，OpenCV 去马赛克 / JPEG 编码全按 -O0 跑。
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
  set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS Debug Release RelWithDebInfo MinSizeRel)
endif()
message(STATUS "hik_camera: CMAKE_BUILD_TYPE = ${CMAKE_BUILD_TYPE}")

## Use C++17（rclcpp/rclcpp/logging.hpp 用了 std::is_convertible_v 等 C++17 特性；
## 之前靠 cv_bridge 间接引入才碰巧能编，OpenCV 一换顺序就暴露了）
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
add_definitions(-Wall -Werror)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake_auto REQUIRED)
find_package(OpenCV REQUIRED)   # Bayer->BGR 去马赛克用它，比 SDK 的 ConvertPixelType 快约 6 倍
ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/hik_camera_node.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC hikSDK/include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME} ${OpenCV_LIBS})

# V-44：架构判断与报错统一用 CMAKE_SYSTEM_PROCESSOR（目标机架构），
# 以前判断用它、报错却打印 CMAKE_HOST_SYSTEM_PROCESSOR，交叉编译时会自相矛盾
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64|AMD64)$")
  set(HIKSDK_ARCH_DIR amd64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
  set(HIKSDK_ARCH_DIR arm64)
else()
  message(FATAL_ERROR "Unsupported target architecture: ${CMAKE_SYSTEM_PROCESSOR} "
    "(hikSDK/lib only ships amd64 and arm64)")
endif()
message(STATUS "hik_camera: hikSDK arch = ${HIKSDK_ARCH_DIR}")
target_link_directories(${PROJECT_NAME} PUBLIC hikSDK/lib/${HIKSDK_ARCH_DIR})
# 运行期（含 systemd 启动）不靠 LD_LIBRARY_PATH 也能找到 hikSDK 的 .so：
# 组件库装在 lib/（$ORIGIN），独立可执行文件装在 lib/hik_camera/（$ORIGIN/..）
set(CMAKE_BUILD_RPATH "${CMAKE_CURRENT_SOURCE_DIR}/hikSDK/lib/${HIKSDK_ARCH_DIR}")
set(CMAKE_INSTALL_RPATH "$ORIGIN;$ORIGIN/..")
install(
  DIRECTORY hikSDK/lib/${HIKSDK_ARCH_DIR}/
  DESTINATION lib
)

target_link_libraries(${PROJECT_NAME}
  FormatConversion
  MediaProcess
  MvCameraControl
  MVRender
  MvUsb3vTL
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN hik_camera::HikCameraNode
  EXECUTABLE ${PROJECT_NAME}_node
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_copyright
    ament_cmake_cpplint
    ament_cmake_uncrustify
  )
  ament_lint_auto_find_test_dependencies()

  # 格式检查默认不进 colcon test（存量代码尚未按 .clang-format 全量重排）。
  # 开启：colcon build --cmake-args -DDART_ENABLE_FORMAT_TEST=ON
  option(DART_ENABLE_FORMAT_TEST "把 clang-format 检查加进 colcon test" OFF)
  if(DART_ENABLE_FORMAT_TEST)
    find_package(ament_clang_format REQUIRED)
    ament_clang_format(test_clang_format CONFIG_FILE .clang-format src/*.cpp tools/*.cpp)
  endif()
endif()

ament_auto_package(
  INSTALL_TO_SHARE
  config
  launch
)
