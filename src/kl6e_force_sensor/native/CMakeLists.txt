cmake_minimum_required(VERSION 3.16)
project(kl6e_pdo_logger LANGUAGES CXX)
find_path(ETHERCAT_INCLUDE_DIR ecrt.h HINTS /usr/local/include /opt/etherlab/include REQUIRED)
find_library(ETHERCAT_LIBRARY ethercat HINTS /usr/local/lib /opt/etherlab/lib REQUIRED)
find_package(Threads REQUIRED)
add_executable(kl6e_pdo_logger kl6e_pdo_logger.cpp)
target_compile_features(kl6e_pdo_logger PRIVATE cxx_std_17)
target_compile_options(kl6e_pdo_logger PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(kl6e_pdo_logger PRIVATE ${ETHERCAT_INCLUDE_DIR})
target_link_libraries(kl6e_pdo_logger PRIVATE ${ETHERCAT_LIBRARY} Threads::Threads)

# Standalone SDO benchmark: persistent userspace handle, no PDO/ROS setup.
add_executable(kl6e_sdo_benchmark kl6e_sdo_benchmark.cpp)
target_compile_features(kl6e_sdo_benchmark PRIVATE cxx_std_17)
target_compile_options(kl6e_sdo_benchmark PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(kl6e_sdo_benchmark PRIVATE ${ETHERCAT_INCLUDE_DIR})
target_link_libraries(kl6e_sdo_benchmark PRIVATE ${ETHERCAT_LIBRARY})

include(CTest)
if(BUILD_TESTING)
  # Link the same program against fake API symbols; tests cannot reach hardware.
  add_executable(test_sdo_benchmark_fake kl6e_sdo_benchmark.cpp test/fake_ecrt_sdo.cpp)
  target_compile_features(test_sdo_benchmark_fake PRIVATE cxx_std_17)
  target_compile_options(test_sdo_benchmark_fake PRIVATE -Wall -Wextra -Wpedantic)
  target_include_directories(test_sdo_benchmark_fake PRIVATE ${ETHERCAT_INCLUDE_DIR})
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME sdo_benchmark_fake
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_sdo_benchmark.py
      $<TARGET_FILE:test_sdo_benchmark_fake>)
endif()
