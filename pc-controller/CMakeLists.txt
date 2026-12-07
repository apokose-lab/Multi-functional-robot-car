cmake_minimum_required(VERSION 3.20)
project(robot_cleaner_pc LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Default to -O3 optimization even in single-config / Debug CLion profiles so SLAM runs < 2ms per scan!
if (CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(-O3 -Wall -Wextra -Wno-unused-parameter)
elseif (MSVC)
    add_compile_options(/O2 /W3)
endif()

add_executable(robot_cleaner_pc
    main.cpp
    GlassPassageTest.cpp
    VisualAlignTest.cpp
    CoreSlamNav.cpp
    RoomMissionAndSim.cpp
    UdpAndWebServer.cpp
)

if (EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../lib/LIDAR-C1")
    target_include_directories(robot_cleaner_pc PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../lib/LIDAR-C1")
elseif (EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../firmware/lib/LIDAR-C1")
    target_include_directories(robot_cleaner_pc PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../firmware/lib/LIDAR-C1")
endif()

# Shared UDP wire format (NetProtocol.h); host-compilable, no Arduino headers.
target_include_directories(robot_cleaner_pc PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../lib/RobotProtocol")
# Directional safety rules shared with the Brain (ObstacleAvoidance.h).
target_include_directories(robot_cleaner_pc PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../lib/Safety")
# Shared robot dimensions and safety distances (RobotConstants.h).
target_include_directories(robot_cleaner_pc PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../lib/RobotConstants")

if (WIN32)
    target_link_libraries(robot_cleaner_pc PRIVATE ws2_32)
endif()

if (MINGW)
    target_link_options(robot_cleaner_pc PRIVATE -static-libgcc -static-libstdc++)
    get_filename_component(mingw_bin "${CMAKE_CXX_COMPILER}" DIRECTORY)
    set(pthread_runtime "${mingw_bin}/libwinpthread-1.dll")
    if (EXISTS "${pthread_runtime}")
        add_custom_command(TARGET robot_cleaner_pc POST_BUILD
            COMMAND "${CMAKE_COMMAND}" -E copy_if_different
                "${pthread_runtime}" "$<TARGET_FILE_DIR:robot_cleaner_pc>"
            VERBATIM
        )
    endif()
endif()

# Built-in self-tests: `ctest --test-dir pc-controller/build` (add `-C Release` etc. for multi-config generators).
enable_testing()
add_test(NAME glass_test COMMAND robot_cleaner_pc --glass-test)
add_test(NAME headless_test COMMAND robot_cleaner_pc --headless-test)
add_test(NAME align_test COMMAND robot_cleaner_pc --align-test)
