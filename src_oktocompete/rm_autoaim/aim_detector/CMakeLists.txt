cmake_minimum_required(VERSION 3.10)
project(aim_detector)

## Use C++14
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## 启用 warnings 确保代码整洁
add_definitions(-Wall -Werror)

## 导出编译命令供clangd使用
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

#######################
## 查找依赖 ##
#######################

find_package(ament_cmake_auto REQUIRED)
find_package(OpenCV REQUIRED)


ament_auto_find_build_dependencies()

###########
## 构建 ##
###########

ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)



target_include_directories(${PROJECT_NAME} 
  PUBLIC 
  ${OpenCV_INCLUDE_DIRS}
  #${AIM_MSG_INCLUDE_DIR}
)

target_link_libraries(${PROJECT_NAME} 
  ${OpenCV_LIBS}
  #aim_msg::aim_msg__rosidl_typesupport_cpp
  #rosidl_typesupport_cpp::rosidl_typesupport_cpp
)

# 修正：确保插件名与实际类名一致
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN rm_autoaim::aim_detector_node  # 类名通常首字母大写，与头文件保持一致
  EXECUTABLE aim_detector_node
)

#############
## 测试 ##
#############

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_copyright
    ament_cmake_uncrustify
    ament_cmake_cpplint
  )
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest)
  
  # 节点启动测试
  ament_add_gtest(test_node_startup test/test_node_startup.cpp)
  if(TARGET test_node_startup)  # 确保目标存在再配置
    target_link_libraries(test_node_startup 
      ${PROJECT_NAME}
      aim_msg::aim_msg__rosidl_typesupport_cpp
      rclcpp::rclcpp  # 显式链接rclcpp，避免节点依赖缺失
    )
    target_include_directories(test_node_startup
      PUBLIC
      ${AIM_MSG_INCLUDE_DIR}
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>  # 确保测试能找到detector_node.hpp
    )
    # 关键：指定测试文件安装路径（与主程序同目录）
    install(TARGETS test_node_startup
      DESTINATION lib/${PROJECT_NAME}
    )
  endif()

  # 数字分类器测试
  ament_add_gtest(test_number_cls test/test_number_cls.cpp)
  if(TARGET test_number_cls)
    target_link_libraries(test_number_cls 
      ${PROJECT_NAME}
      aim_msg::aim_msg__rosidl_typesupport_cpp
      opencv_core  # 显式链接OpenCV核心库
    )
    target_include_directories(test_number_cls
      PUBLIC
      ${AIM_MSG_INCLUDE_DIR}
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    )
    # 关键：安装测试文件
    install(TARGETS test_number_cls
      DESTINATION lib/${PROJECT_NAME}
    )
  endif()

endif()

#############
## 安装 ##
#############

ament_auto_package(
  INSTALL_TO_SHARE
  model
)