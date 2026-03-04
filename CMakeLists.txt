cmake_minimum_required(VERSION 3.10)
project(MMRadarParser)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 添加可执行文件
add_executable(mmradar_parser
    main.cpp
    MMRadarParser.cpp
)

# 链接pthread库
target_link_libraries(mmradar_parser pthread)

# 安装目标
install(TARGETS mmradar_parser DESTINATION bin)
