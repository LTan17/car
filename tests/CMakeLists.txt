add_executable(test_camera hardware/test_camera.cpp)
target_link_libraries(test_camera PRIVATE hardware)

add_executable(test_motor hardware/test_motor.cpp)
target_link_libraries(test_motor PRIVATE hardware sensor)

add_executable(test_servo hardware/test_servo.cpp)
target_link_libraries(test_servo PRIVATE hardware)  

add_executable(test_position position/test_position.cpp)
target_link_libraries(test_position PRIVATE hardware sensor position Threads::Threads)

add_executable(test_ekf position/test_ekf.cpp)
target_link_libraries(test_ekf PRIVATE hardware sensor position Threads::Threads)

add_executable(test_bno055 hardware/test_bno055.cpp)
target_link_libraries(test_bno055 PRIVATE sensor)

add_executable(test_pmw3901 hardware/test_pmw3901.cpp)
target_link_libraries(test_pmw3901 PRIVATE sensor)

add_executable(test_uwb hardware/test_uwb.cpp)
target_link_libraries(test_uwb PRIVATE sensor)

add_executable(test_oled hardware/test_oled.cpp)
target_link_libraries(test_oled PRIVATE hardware)

add_executable(test_lane_infer perception/test_lane_infer.cpp)
target_link_libraries(test_lane_infer PRIVATE hardware perception)

add_executable(test_sign_infer perception/test_sign_infer.cpp)
target_link_libraries(test_sign_infer PRIVATE hardware perception)

add_executable(test_lane_sign_infer perception/test_lane_sign_infer.cpp)
target_link_libraries(test_lane_sign_infer PRIVATE hardware perception control)
