cmake_minimum_required(VERSION 3.16)
project(guide_robot)
find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf launch config worlds maps
        DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
        scripts/cliff_safety_node.py
        scripts/guide_command_node.py
        scripts/battery_sim.py
        scripts/com_report.py
        tools/render_views.py
        DESTINATION lib/${PROJECT_NAME})

ament_package()
