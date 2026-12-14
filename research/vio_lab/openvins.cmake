
add_executable(openvins_replay /opt/anda/openvins_replay.cpp)
target_link_libraries(openvins_replay ov_msckf_lib)
