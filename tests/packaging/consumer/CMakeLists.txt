# A project outside the repository that uses the INSTALLED rtctrl package.
# tests/packaging/consumer_check.sh copies it out of the tree and configures
# it with CMAKE_PREFIX_PATH set to the install prefix and nothing else
# (mi-lib's bin/ on PATH, as the package requires).
cmake_minimum_required(VERSION 3.16)
project(rtctrl_consumer LANGUAGES CXX)

find_package(rtctrl CONFIG REQUIRED)

add_executable(rtctrl_consumer main.cpp)
target_link_libraries(rtctrl_consumer PRIVATE rtctrl::rtctrl)
target_compile_definitions(rtctrl_consumer PRIVATE
  RTCTRL_DATA_DIR="${rtctrl_DATA_DIR}")
