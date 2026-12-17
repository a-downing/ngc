# Keep test inputs independent of operator settings. Only the production
# loaders and subprocesses need these values materialized as files.
set(NGC_TEST_DIR "${CMAKE_CURRENT_BINARY_DIR}/test-fixtures")
add_library(ngc_test_fixtures INTERFACE)
target_compile_definitions(ngc_test_fixtures INTERFACE NGC_TEST_DIR="${NGC_TEST_DIR}")

# The CAM regression only needs the final operation from this tracked program.
# Historical standalone diagnostic source trees omit the CAM inputs.
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/1002_3d.ngc")
    configure_file(1002_3d.ngc "${NGC_TEST_DIR}/1002_3d.ngc" COPYONLY)
endif()

set(machine_fixture [=[
[machine]
units = "inch"
coordinates = ["x", "y", "z"]

[trajectory]
path_acceleration = 25.1
path_jerk = 101
rapid_velocity = 3.33
arc_chord_tolerance = 0.0001
lookahead_duration = 2.0

[simulation]
servo_period = 0.001
scheduler_period = 0.01

[feed_hold]
tangential_acceleration = 5.0
tangential_jerk = 25.0

[jogging]
acceleration = 5.0
jerk = 25.0

[pendant]
enabled = true
driver = "vistacnc_p2s"

[pendant.step]
fine_distance = 0.001
coarse_distance = 0.01

[pendant.velocity]
full_scale_counts_per_second = 400.0
max_velocity_percent = 100
lease_duration = 0.1

[axes.x]
joints = [0]
minimum = -14.0
maximum = 13.75
max_velocity = 3.33333333333
max_acceleration = 5.1
max_jerk = 101

[axes.y]
joints = [1, 2]
minimum = 0
maximum = 33.25
max_velocity = 3.33333333333
max_acceleration = 5.1
max_jerk = 101

[axes.z]
joints = [3]
minimum = -8.5
maximum = 0.001
max_velocity = 3.33333333333
max_acceleration = 5.1
max_jerk = 101

[probing]
input = "tool_probe"
condition = "active"

[[joints]]
id = 0
name = "x"
axis = "x"
coordinate_scale = 1.0
minimum = -14.0
maximum = 13.75
max_velocity = 3.33333333333
max_acceleration = 5.1
max_jerk = 101

[joints.homing]
input = "shared_home"
condition = "active"
home_position = 12.75
switch_position = 13.85
search_velocity = 0.6
latch_velocity = 0.06
backoff_distance = 0.25
final_velocity = 0.0

[[joints]]
id = 1
name = "y1"
axis = "y"
coordinate_scale = 1.0
minimum = -0.1
maximum = 33.25
max_velocity = 3.33333333333
max_acceleration = 25.1
max_jerk = 101

[joints.homing]
input = "shared_home"
condition = "active"
home_position = 1
switch_position = -0.1
search_velocity = -0.6
latch_velocity = -0.06
backoff_distance = 0.25
final_velocity = 0.0

[[joints]]
id = 2
name = "y2"
axis = "y"
coordinate_scale = 1.0
minimum = -0.1
maximum = 33.25
max_velocity = 3.33333333333
max_acceleration = 25.1
max_jerk = 101

[joints.homing]
input = "y2_home"
condition = "active"
home_position = 1
switch_position = -0.14
search_velocity = -0.6
latch_velocity = -0.06
backoff_distance = 0.25
final_velocity = 0.0

[[joints]]
id = 3
name = "z"
axis = "z"
coordinate_scale = 1.0
minimum = -8.5
maximum = 0.001
max_velocity = 3.33333333333
max_acceleration = 25.1
max_jerk = 101

[joints.homing]
input = "shared_home"
condition = "active"
home_position = -1
switch_position = 0.1
search_velocity = 0.6
latch_velocity = 0.06
backoff_distance = 0.25
final_velocity = 0.0

[homing]
require_before_motion = false

[[homing.groups]]
name = "z"
sequence = 0
joints = [3]

[[homing.groups]]
name = "x"
sequence = 1
joints = [0]

[[homing.groups]]
name = "y_gantry"
sequence = 2
joints = [1, 2]
start_together = true
stop_each_joint_on_trigger = true
final_move_together = true

[digital_inputs]
tool_probe = 0
shared_home = 1
y2_home = 2
]=])
file(GENERATE OUTPUT "${NGC_TEST_DIR}/simulation.toml" CONTENT "${machine_fixture}")

string(APPEND machine_fixture [=[
external_enable = 3

[machine_executor]
executable = "ngc_ipc_test_peer"
configuration = "ipc_test_peer.toml"
servo_period = 0.001
]=])
file(GENERATE OUTPUT "${NGC_TEST_DIR}/machine.toml" CONTENT "${machine_fixture}")
unset(machine_fixture)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    file(GENERATE OUTPUT "${NGC_TEST_DIR}/ipc_test_peer.toml" CONTENT [=[
[runtime]
realtime_cpu = 3
realtime_priority = 98
lock_memory = true
]=])

    file(GENERATE OUTPUT "${NGC_TEST_DIR}/physical_backend.toml" CONTENT [=[
[runtime]
realtime_cpu = 3
realtime_priority = 98
lock_memory = true

[motion]
driver = "mesa_hostmot2"
address = "10.10.10.10"
expected_board = "7i96"

watchdog_timeout = 0.005

io_program = """
mov external_enable, external_enable_field

not r0, shared_home_field
mov shared_home, r0

not r1, probe_0_field
not r2, probe_1_field
and r3, r1, r2
debounce tool_probe, r3, 10ms

not r4, y2_home_field
mov y2_home, r4
"""

[motion.field_inputs]
shared_home_field = 1
external_enable_field = 2
probe_0_field = 3
probe_1_field = 4
y2_home_field = 5

[motion.safety]
enable_input = "external_enable"
active = "high"

[motion.units]
linear = "mm"
angular = "degree"

[motion.step_timing]
step_length = 0.000005
step_space = 0.000005
direction_setup = 0.000010
direction_hold = 0.000010

[motion.dpll]
enabled = true
stepgen_timer = 1
stepgen_sample_offset = -0.000500
maximum_phase_error = 0.000400
convergence_cycles = 100

[[motion.stepgens]]
joint = 0
channel = 1
steps_per_unit = 160.0
invert_direction = false
position_gain = 500.0
maximum_correction_velocity = 5.0
maximum_generated_step_error = 2.0

[[motion.stepgens]]
joint = 1
channel = 2
steps_per_unit = 160.0
invert_direction = false
position_gain = 500.0
maximum_correction_velocity = 5.0
maximum_generated_step_error = 2.0

[[motion.stepgens]]
joint = 2
channel = 3
steps_per_unit = 160.0
invert_direction = false
position_gain = 500.0
maximum_correction_velocity = 5.0
maximum_generated_step_error = 2.0

[[motion.stepgens]]
joint = 3
channel = 0
steps_per_unit = 160.0
invert_direction = false
position_gain = 500.0
maximum_correction_velocity = 5.0
maximum_generated_step_error = 2.0

[spindle]
enabled = false
driver = "huanyang_hycomm"
device = "/dev/ttyUSB0"
baud = 9600
data_bits = 8
parity = "none"
stop_bits = 1
slave_address = 1
maximum_speed = 24000
at_speed_tolerance = 0.02
]=])
endif()
