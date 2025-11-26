cmake_minimum_required(VERSION 3.0.2)
project(pub_dpsd_pkg)

SET(CMAKE_BUILD_TYPE "Debug")  
SET(CMAKE_CXX_FLAGS_DEBUG "$ENV{CXXFLAGS} -O0 -Wall -g -ggdb")
SET(CMAKE_CXX_FLAGS_RELEASE "$ENV{CXXFLAGS} -O3 -Wall")

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  serial
  geometry_msgs
)
find_package(OpenCV 3 REQUIRED)
find_Package(Ceres REQUIRED)
find_package(Threads REQUIRED)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${PROJECT_SOURCE_DIR}/include/ 
  ${OpenCV_INCLUDE_DIRS}
  ${CERES_INCLUDE_DIRS}
  "/usr/local/include/eigen3/"
)

catkin_package()

add_executable(pub_dpsd_node main/main.cpp src/read_serial_thread.cpp)
add_dependencies(pub_dpsd_node ${pub_dpsd_node_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS} )
target_link_libraries(pub_dpsd_node ${catkin_LIBRARIES} ${OpenCV_LIBS} ${CERES_LIBRARIES} Threads::Threads )

#节点执行命令：
#//sudo chmod +7 /dev/ttyUSB0：打开串口
#roscore
#rosrun pub_dpsd_pkg pub_dpsd_node
#rostopic:查看已发布话题
#rostopic echo /话题名称：打印该话题消息
#rostopic hz /话题名称：查看消息发布速率

#2024年7月16日
#此程序配合STM32f429单片机使用，接收串口传递的PSD光斑信息后进行处理，进而获得PSD的坐标;
#由钟蕊阳进行了大部分的开发工作包括程序的整体框架设计、收据接收并存储至队列，以及opencv的PNP算法适配;
#刘作源在其基础上进行了一定的修改，包括使用ceres处理数据并将解算的psd坐标信息包转为消息进行发布。

#2025年6月4日
#在建立新的ros工作空间后并编译发现无法找到新的pkg的问题，可以在隐藏文件中的.bashrc文件中将其他的export进行注释，只留下最新的工作空间的.bash与.sh文件并对其进行export
#欧阳斯瑞已将单psd定位代码修改为双psd定位代码

#20256月24日
#新建ros工作空间并编译后无法找到新的包和节点问题，可以重新创建ros工作空间，在终端中将source的指令写入.bashrc文件，具体如下
#echo "source ~/catkin_DPSDpub/devel/setup.bash" >> ~/.bashrc
#source ~/.bashrc
