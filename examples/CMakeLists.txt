add_executable(make_motion make_motion.cpp)
target_link_libraries(make_motion PRIVATE rtctrl::rtctrl)

add_executable(make_pose make_pose.cpp)
target_link_libraries(make_pose PRIVATE rtctrl::rtctrl)
target_include_directories(make_pose PRIVATE ${CMAKE_SOURCE_DIR}/apps)

add_executable(x7_wave x7_wave.cpp)
target_link_libraries(x7_wave PRIVATE rtctrl::rtctrl)

add_executable(x7_ct_mass_error x7_ct_mass_error.cpp)
target_link_libraries(x7_ct_mass_error PRIVATE rtctrl::rtctrl)

# A minimal program of one's own on the reply-paced 1 kHz loop: library
# headers only (no include path into apps/).
add_executable(x7_float_1khz x7_float_1khz.cpp)
target_link_libraries(x7_float_1khz PRIVATE rtctrl::rtctrl)
