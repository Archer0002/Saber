#指定CMake最低版本
cmake_minimum_required (VERSION 3.8)

#指定项目名称
project ("Saber")

#指定c++标准
set(CMAKE_CXX_STANDARD 11)

#指定头文件路径
set(CMAKE_INCLUDE_CURRENT_DIR ON)
include_directories(INCLUDE_DIRS "Include")
include_directories("Include/Kvaser_H")
include_directories("Include/Controller_H")
include_directories("Include/Sensor_H")



include_directories(KVASER_INCLUDE_DIRS "D:/Robotic/下肢假肢/毕业设计/系统集成/Lower_limb_system/Kvasersdk/INC"
                    EIGEN3_INCLUDE_DIRS "D:/Robotic/下肢假肢/毕业设计/系统集成/Lower_limb_system/eigen/eigen-3.4.0")
link_directories(KVASER_LIBRARY_DIRS "D:/Robotic/下肢假肢/毕业设计/系统集成/Lower_limb_system/Kvasersdk/Lib/x64" )


set(SRC
    "Src/Kvaser_CPP/kvaser.cpp"
    "Src/Kvaser_CPP/KvaserLeg.cpp"
    "Src/Kvaser_CPP/highprecisiontimer.cpp"
    "SRC/Kvaser_CPP/AsyncCANManager.cpp"
    "Src/Controller_CPP/PIDcontrol.cpp"
    "Src/Controller_CPP/RBFNetwork.cpp"
    "Src/Controller_CPP/RBFAdaptiveController.cpp"
    "Src/Sensor_CPP/DeviceModel.cpp"
    "Src/Sensor_CPP/Linear_Mapping.cpp"
    "Src/Sensor_CPP/TcpService.cpp"
    "Src/Sensor_CPP/UdpService.cpp"
)

#将源代码添加到此项目的可执行文件。
add_executable (${PROJECT_NAME} Saber.cpp ${SRC})


target_link_libraries(Saber "D:/Robotic/下肢假肢/毕业设计/系统集成/Lower_limb_system/Kvasersdk/Lib/x64/canlib32.lib")

# 链接Winsock库
target_link_libraries(Saber ws2_32)