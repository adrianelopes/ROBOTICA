cmake_minimum_required(VERSION 3.8)
project(projeto_final_bt)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Interface entre a árvore (C++) e as habilidades (Python, pacote projeto_final):
# uma ação para o que demora (navegar, mandar comando e esperar a resposta) e um
# serviço para as condições, que a árvore consulta a cada tick.
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/Habilidade.action"
  "srv/Condicao.srv"
)

add_executable(arvore_bt src/arvore_bt.cpp)
ament_target_dependencies(arvore_bt rclcpp rclcpp_action behaviortree_cpp_v3 ament_index_cpp)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(arvore_bt "${cpp_typesupport_target}")

install(TARGETS arvore_bt DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY arvores DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()
