cmake_minimum_required(VERSION 3.8) 
project(rm_camera) 

# 3. 设置 C++ 标准为 C++14
#    确保编译器使用 C++14 标准进行编译
set(CMAKE_CXX_STANDARD 14)
# 4. 强制要求 C++14 标准，如果编译器不支持则会报错
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 5. 添加编译选项：-Wall 开启所有警告，-Werror 将警告视为错误
#    这有助于编写更规范的代码，避免潜在问题
add_definitions(-Wall -Werror)

# 6. 导出编译命令数据库，供 clangd 等语言服务器使用
#    用于代码补全、跳转等 IDE 功能支持
## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 7. 查找并加载 ament_cmake_auto 包（ROS 2 构建系统组件）
#    ament_cmake_auto 是 ROS 2 中简化 CMake 配置的工具
find_package(ament_cmake_auto REQUIRED)

# 8. 自动查找项目依赖并添加到构建系统中
#    替代了手动查找每个依赖包的繁琐过程
ament_auto_find_build_dependencies()

# 9. 使用自动模式添加共享库（动态链接库）
#    库名称为项目名 ${PROJECT_NAME}，源文件为 src/camera_node.cpp
ament_auto_add_library(${PROJECT_NAME} SHARED
  src/camera_node.cpp
)

# 10. 为目标库添加公共头文件搜索路径
#     使编译器能找到 camera_sdk/include 目录下的头文件
target_include_directories(${PROJECT_NAME} PUBLIC camera_sdk/include)

# 11. 判断系统架构是否为 x86_64（64位 Intel/AMD 处理器）
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
# 12. 为 x86_64 架构添加库文件搜索路径
  target_link_directories(${PROJECT_NAME} PUBLIC camera_sdk/lib/amd64)
   # 13. 安装 amd64 架构的库文件到系统 lib 目录
  install(
    DIRECTORY camera_sdk/lib/amd64/
    DESTINATION lib
  )
else()# 17. 如果是其他架构，抛出致命错误并终止构建,如果是aarch64架构的需要重新导入camera_sdk文件
  message(FATAL_ERROR "Unsupport host system architecture: ${CMAKE_HOST_SYSTEM_PROCESSOR}!")
endif()

# 18. 为目标库链接指定的依赖库
#     这些是海康相机 SDK 所需的库文件
target_link_libraries(${PROJECT_NAME}
  FormatConversion      # 格式转换库
  MediaProcess          # 媒体处理库
  MvCameraControl       # 相机控制库
  MVRender              # 渲染库
  MvUsb3vTL             # USB3.0 传输层库
)
# 19. 注册 ROS 2 组件节点
#     将 RM_camera::CameraNode 插件注册为可执行节点 ${PROJECT_NAME}_node
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN rm_camera::camera_node
  EXECUTABLE camera_node
)

install(TARGETS
  camera_node
  DESTINATION lib/${PROJECT_NAME}  # 安装路径：install/rm_camera/lib/rm_camera/
)

# 20. 如果开启测试构建（如执行 colcon test 时）
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED) # 21. 查找 ament_lint_auto 包（ROS 2 代码检查工具）
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_copyright
    ament_cmake_cpplint
    ament_cmake_uncrustify
  )
  ament_lint_auto_find_test_dependencies()
endif()
  # 22. 排除部分代码检查项
  #     这里排除了版权检查、cpplint 和代码格式化检查
ament_auto_package(
  INSTALL_TO_SHARE
  config
  launch
)
