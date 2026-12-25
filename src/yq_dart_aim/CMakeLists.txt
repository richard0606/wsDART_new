cmake_minimum_required(VERSION 3.16)  # target_link_directories(3.13)、CMAKE_BUILD_RPATH(3.8+)；Humble 自带 3.22
project(yq_dart_aim)

# V-13：没指定 BuildType 时默认 Release。以前 colcon build 不带 --cmake-args 时是空值，
# GCC 不加任何 -O，手写的质心加权/解码循环全按 -O0 跑，白白慢 2~3 倍。
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
  set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS Debug Release RelWithDebInfo MinSizeRel)
endif()
message(STATUS "yq_dart_aim: CMAKE_BUILD_TYPE = ${CMAKE_BUILD_TYPE}")

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(ament_index_cpp REQUIRED)

# 自定义消息：双相机融合链路共用
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DartDetection.msg"
  "msg/McuState.msg"
  "msg/DartFusionStatus.msg"
  DEPENDENCIES std_msgs
)

# 公共源码：节点与单元测试共用（V-41）
add_library(yq_dart_aim_core STATIC
  src/image_processor.cpp
  src/target_detector.cpp
  src/model_detector.cpp
  src/model_backend.cpp
  src/coordinate_calculator.cpp
  src/serial_manager.cpp
  src/param_registry.cpp
  src/param_tuner.cpp
  src/yaml_writer.cpp
  src/kalman_filter.cpp
  src/fusion_arbiter.cpp
)
target_include_directories(yq_dart_aim_core PUBLIC
  include
  ${OpenCV_INCLUDE_DIRS}
)
ament_target_dependencies(yq_dart_aim_core
  rclcpp
  rcl_interfaces
  sensor_msgs
  cv_bridge
  std_msgs
  geometry_msgs
  OpenCV
  ament_index_cpp
)
target_link_libraries(yq_dart_aim_core ${OpenCV_LIBS})

add_executable(dart_aim_node
  src/dart_aim_node.cpp
)
target_link_libraries(dart_aim_node yq_dart_aim_core)
# B 代理会在 dart_aim_node 里发布 DartDetection / 订阅 McuState，需要本包消息类型支持
rosidl_target_interfaces(dart_aim_node ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_executable(dart_fusion_node
  src/dart_fusion_node.cpp
)
target_link_libraries(dart_fusion_node yq_dart_aim_core)
rosidl_target_interfaces(dart_fusion_node ${PROJECT_NAME} "rosidl_typesupport_cpp")

# ==================== 推理后端（可多选，运行期用 infer_backend 参数切换）====================
#   CPU(ORT) : ONNX Runtime，跑切好的 .onnx
#   BPU      : RDK X5 hobot_dnn，跑量化 .bin（板子部署用）
#   OpenVINO : Intel CPU/iGPU，跑同一份 .onnx（x86 部署用）
#   DNN      : OpenCV DNN，跑 .onnx（备选，比 ORT 慢）
#
# 依赖能找到就把后端编进程序（自动探测），也可以显式关闭：
#   colcon build --cmake-args -DDART_ENABLE_BPU=OFF -DDART_ENABLE_ORT=OFF
# 下面这条决定 params.yaml 写 auto 时的首选后端；AUTO（默认）表示按平台自动选：
#   BPU -> OpenVINO -> ORT -> DNN
#   colcon build --cmake-args -DDART_INFER_BACKEND=BPU
set(DART_INFER_BACKEND "AUTO" CACHE STRING "默认推理后端: AUTO | CPU | BPU | OPENVINO | DNN")
set_property(CACHE DART_INFER_BACKEND PROPERTY STRINGS AUTO CPU BPU OPENVINO DNN)
set(DART_ENABLE_BPU "AUTO" CACHE STRING "编译 BPU 后端: AUTO|ON|OFF")
set(DART_ENABLE_ORT "AUTO" CACHE STRING "编译 ORT 后端: AUTO|ON|OFF")
set(DART_ENABLE_DNN "AUTO" CACHE STRING "编译 DNN 后端: AUTO|ON|OFF")
set(DART_ENABLE_OPENVINO "AUTO" CACHE STRING "编译 OpenVINO 后端: AUTO|ON|OFF")
set(ORT_ROOT "" CACHE PATH "ONNX Runtime 根目录（含 include/ 与 lib/），留空则从系统路径找")

# ── BPU: hobot_dnn ──
set(_bpu_ok OFF)
if(NOT DART_ENABLE_BPU STREQUAL "OFF")
  find_path(DART_BPU_INCLUDE_DIR hobot/dnn/hb_dnn.h
    PATHS /usr/include /usr/local/include /usr/include/hobot /opt/ros/humble/include)
  find_library(DART_BPU_LIBRARY NAMES dnn
    PATHS /usr/lib /usr/local/lib /usr/lib/aarch64-linux-gnu /usr/hobot/lib)
  if(DART_BPU_INCLUDE_DIR AND DART_BPU_LIBRARY)
    set(_bpu_ok ON)
  elseif(DART_ENABLE_BPU STREQUAL "ON")
    message(FATAL_ERROR "DART_ENABLE_BPU=ON 但找不到 hobot_dnn（头文件 ${DART_BPU_INCLUDE_DIR} / 库 ${DART_BPU_LIBRARY}）")
  else()
    message(STATUS "yq_dart_aim: 未找到 hobot_dnn，跳过 BPU 后端")
  endif()
endif()
if(_bpu_ok)
  target_sources(yq_dart_aim_core PRIVATE src/model_backend_bpu.cpp)
  target_include_directories(yq_dart_aim_core PUBLIC ${DART_BPU_INCLUDE_DIR})
  # 注意：ament_target_dependencies 内部用的是 plain 签名，同一 target 混用
  # plain/keyword 会直接 CMake Error，所以这里一律 plain（imported target 自带接口）。
  target_link_libraries(yq_dart_aim_core ${DART_BPU_LIBRARY})
  target_compile_definitions(yq_dart_aim_core PUBLIC DART_HAVE_BPU)
  message(STATUS "yq_dart_aim: BPU 后端 = 启用 (${DART_BPU_LIBRARY})")
endif()

# ── CPU: ONNX Runtime ──
set(_ort_ok OFF)
if(NOT DART_ENABLE_ORT STREQUAL "OFF")
  if(ORT_ROOT AND EXISTS "${ORT_ROOT}/include/onnxruntime_cxx_api.h")
    set(ORT_LIB onnxruntime)
    set(_ort_include "${ORT_ROOT}/include")
    set(_ort_linkdir "${ORT_ROOT}/lib")
  else()
    find_path(ORT_INCLUDE_DIR onnxruntime_cxx_api.h
      PATHS /usr/include /usr/local/include /usr/include/onnxruntime /usr/local/include/onnxruntime)
    find_library(ORT_LIB onnxruntime
      PATHS /usr/lib /usr/local/lib /usr/lib/x86_64-linux-gnu /usr/lib/aarch64-linux-gnu)
    set(_ort_include ${ORT_INCLUDE_DIR})
    set(_ort_linkdir "")
  endif()
  if(ORT_LIB AND _ort_include)
    set(_ort_ok ON)
  elseif(DART_ENABLE_ORT STREQUAL "ON")
    message(FATAL_ERROR
      "DART_ENABLE_ORT=ON 但找不到 ONNX Runtime（头文件 onnxruntime_cxx_api.h / 库 libonnxruntime.so）。\n"
      "  指定路径：-DORT_ROOT=/path/to/onnxruntime-linux-aarch64\n"
      "  或关掉：  -DDART_ENABLE_ORT=OFF")
  else()
    message(STATUS "yq_dart_aim: 未找到 ONNX Runtime，跳过 CPU(ORT) 后端")
  endif()
endif()
if(_ort_ok)
  target_sources(yq_dart_aim_core PRIVATE src/model_backend_ort.cpp)
  target_include_directories(yq_dart_aim_core PUBLIC ${_ort_include})
  if(_ort_linkdir)
    target_link_directories(yq_dart_aim_core PUBLIC ${_ort_linkdir})
    # 把 ORT 库目录写进 RPATH，保证运行时（含 systemd 启动）能找到 libonnxruntime.so。
    # 对本包所有可执行文件生效（节点 + 单测）
    set(CMAKE_BUILD_RPATH "${_ort_linkdir}")
    set(CMAKE_INSTALL_RPATH "${_ort_linkdir}")
  endif()
  target_link_libraries(yq_dart_aim_core ${ORT_LIB})
  target_compile_definitions(yq_dart_aim_core PUBLIC DART_HAVE_ORT)
  message(STATUS "yq_dart_aim: CPU(ORT) 后端 = 启用 (${ORT_LIB})")
endif()

# ── DNN: OpenCV ──
set(_dnn_ok OFF)
if(NOT DART_ENABLE_DNN STREQUAL "OFF")
  set(_dnn_ok ON)
endif()
if(_dnn_ok)
  target_sources(yq_dart_aim_core PRIVATE src/model_backend_dnn.cpp)
  target_link_libraries(yq_dart_aim_core opencv_dnn)
  target_compile_definitions(yq_dart_aim_core PUBLIC DART_HAVE_DNN)
  message(STATUS "yq_dart_aim: DNN(OpenCV) 后端 = 启用")
endif()

# ── OpenVINO: Intel CPU / iGPU ──
set(_ov_ok OFF)
if(NOT DART_ENABLE_OPENVINO STREQUAL "OFF")
  find_package(OpenVINO QUIET)
  if(OpenVINO_FOUND)
    set(_ov_ok ON)
  elseif(DART_ENABLE_OPENVINO STREQUAL "ON")
    message(FATAL_ERROR
      "DART_ENABLE_OPENVINO=ON 但找不到 OpenVINO。\n"
      "  Ubuntu 可 apt install openvino，或安装官方 runtime 后设置 OpenVINO_DIR")
  else()
    message(STATUS "yq_dart_aim: 未找到 OpenVINO，跳过 OpenVINO 后端")
  endif()
endif()
if(_ov_ok)
  target_sources(yq_dart_aim_core PRIVATE src/model_backend_openvino.cpp)
  target_link_libraries(yq_dart_aim_core openvino::runtime)
  target_compile_definitions(yq_dart_aim_core PUBLIC DART_HAVE_OPENVINO)
  message(STATUS "yq_dart_aim: OpenVINO 后端 = 启用 (${OpenVINO_VERSION})")
endif()

if(NOT _bpu_ok AND NOT _ort_ok AND NOT _dnn_ok AND NOT _ov_ok)
  # 四个后端都被显式关闭 = 纯 HSV 色块构建（X5 单相机用，见 tools/build_x5_hsv.sh）。
  # model_backend.cpp 每个分支都有 DART_HAVE_* 保护，零后端也能编译；
  # use_model=false 时完全不碰模型，误设 use_model=true 会明确报错并退回 HSV。
  message(STATUS "yq_dart_aim: 未编译任何模型推理后端（纯 HSV 色块构建）")
endif()

# 编译期指定的默认后端（params.yaml 没写 infer_backend 时生效）；core 里的 chooseDefaultBackend 要用
target_compile_definitions(yq_dart_aim_core PUBLIC
  DART_DEFAULT_INFER_BACKEND="${DART_INFER_BACKEND}")
message(STATUS "yq_dart_aim: 默认推理后端 = ${DART_INFER_BACKEND}")

install(TARGETS
  dart_aim_node
  dart_fusion_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config model
  DESTINATION share/${PROJECT_NAME}
)

# ==================== 单元测试（V-41，不需要硬件）====================
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_serial_protocol test/test_serial_protocol.cpp)
  target_link_libraries(test_serial_protocol yq_dart_aim_core)
  ament_add_gtest(test_sg_filter test/test_sg_filter.cpp)
  target_link_libraries(test_sg_filter yq_dart_aim_core)
  ament_add_gtest(test_model_decode test/test_model_decode.cpp)
  target_link_libraries(test_model_decode yq_dart_aim_core)
  ament_add_gtest(test_yaml_writer test/test_yaml_writer.cpp)
  target_link_libraries(test_yaml_writer yq_dart_aim_core)
  ament_add_gtest(test_param_value test/test_param_value.cpp)
  target_link_libraries(test_param_value yq_dart_aim_core)
  ament_add_gtest(test_param_registry test/test_param_registry.cpp)
  target_link_libraries(test_param_registry yq_dart_aim_core)
  ament_add_gtest(test_target_detector test/test_target_detector.cpp)
  target_link_libraries(test_target_detector yq_dart_aim_core)
  ament_add_gtest(test_kalman_filter test/test_kalman_filter.cpp)
  target_link_libraries(test_kalman_filter yq_dart_aim_core)
  ament_add_gtest(test_fusion_arbiter test/test_fusion_arbiter.cpp)
  target_link_libraries(test_fusion_arbiter yq_dart_aim_core)

  # 格式检查：默认不进 colcon test（存量代码尚未按 .clang-format 重排，等单独一个
  # "只做格式"的提交后再开）。开启：colcon build --cmake-args -DDART_ENABLE_FORMAT_TEST=ON
  option(DART_ENABLE_FORMAT_TEST "把 clang-format 检查加进 colcon test" OFF)
  if(DART_ENABLE_FORMAT_TEST)
    find_package(ament_clang_format REQUIRED)
    ament_clang_format(test_clang_format CONFIG_FILE .clang-format
      src/*.cpp include/yq_dart_aim/*.hpp include/yq_dart_aim/common/*.hpp test/*.cpp)
  endif()
endif()

ament_package()
