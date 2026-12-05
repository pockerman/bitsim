# These need a board, a broker or a camera server; see their pages
BITSIM_ADD_EXAMPLE(arduino_usb)
BITSIM_ADD_EXAMPLE(arduino_wifi)
BITSIM_ADD_EXAMPLE(mqtt_ultrasonic_sensor REQUIRES MQTT)
BITSIM_ADD_EXAMPLE(mqtt_camera REQUIRES MQTT OPENCV)
# With --simulated-motors it runs without a board
BITSIM_ADD_EXAMPLE(real_dc_motors REQUIRES CHRONO MQTT SMOKE_TEST SMOKE_ARGS --simulated-motors)
BITSIM_ADD_EXAMPLE(pi_camera_line_following REQUIRES CHRONO OPENCV)
# The same application in the simulation and, with --board, on a Raspberry Pi; the Pi builds
# bitsim without Chrono, and then the example runs only on the board
IF(BITSIM_CHRONO)
	BITSIM_ADD_EXAMPLE(sim_to_board_line_following REQUIRES OPENCV FILES board_robot.json SMOKE_TEST)
ELSE()
	BITSIM_ADD_EXAMPLE(sim_to_board_line_following REQUIRES OPENCV MQTT FILES board_robot.json)
ENDIF()
