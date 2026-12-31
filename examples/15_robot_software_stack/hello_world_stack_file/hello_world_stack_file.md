\page bitsim_example_hello_world_stack_file Hello world: a stack in a file

The hello world examples so far built their stacks in C++. A stack can also be a JSON file, a **stack
file**, which changes without compiling: a period, a priority or the core of a process is one line of
text. This example reads two of them, runs each for 10 s and prints its report:

- `stack_template.json` has every key a stack file takes, but for `plant_step`, which needs a
  simulated robot. Copy it to start a stack of your own.
- `robot_stack.json` is the stack of a mobile robot: eight tasks in four processes on two cores.

## What it introduces

| Piece | What it is | Here |
| ----- | ---------- | ---- |
| \ref bitsim::runtime::StackSimulation::from_file "StackSimulation::from_file" | builds a stack from a stack file | once for each file |
| \ref bitsim::runtime::TaskRegistry "TaskRegistry" `register_type` | gives a task's code a name that a stack file can use as `"type"` | `"relay"` |
| \ref bitsim::runtime::StackContext "StackContext" | what JSON cannot hold: a robot, a simulated plant, applications | empty |

## The code of a task

A file cannot hold a task's code, so it names it. The program registers the name, with a function that
builds the task from its entry in the file, and the keys of its own that the entry may have:

```cpp
std::shared_ptr<TaskBase> build_relay(const TaskRegistry::json &task, const StackContext &)
{
    return std::make_shared<RelayTask>(utils::io::get_optional<std::string>(task, "subscribes"),
                                       utils::io::get_optional<std::string>(task, "publishes"));
}

TaskRegistry::register_type("relay", {build_relay, {"subscribes", "publishes"}});
```

A relay passes messages from one topic to another, which is enough to see the timing of a stack
before its code is written. A task without a `"type"` has no code, and only takes time on its core.

## The robot's stack

| Process | Core | Scheduling | Tasks |
| ------- | ---- | ---------- | ----- |
| `drivers` | `core0` | `FIFO`, 90 | `imu_driver` every 5 ms, `motor_driver` woken by `/cmd_vel` |
| `control` | `core0` | `FIFO`, 60 | `estimator` woken by `/imu`, `controller` every 20 ms |
| `perception` | `core1` | `NORMAL` | `lidar_driver` every 100 ms, `mapper` woken by `/scan` |
| `navigation` | `core1` | `NORMAL`, nice 5, one thread | `planner` every 500 ms, `battery_monitor` every 100 ms |

## How to run

```
./hello_world_stack_file
./hello_world_stack_file my_stack.json
```

With no file it runs the two above. The output for the robot's stack:

```
robot_stack.json

The run: 10.00 s

task                 process         core       jobs  done  late   response [ms]: min    mean     max     cpu [%]
imu_driver           drivers         core0      2001  2000     0                 0.200   0.200   0.200         4.0
motor_driver         drivers         core0       500   500     0                 0.100   0.100   0.100         0.5
estimator            control         core0      2000  2000     0                 0.500   0.755   1.000        15.1
controller           control         core0       500   500     0                 1.001   1.503   1.999         7.5
lidar_driver         perception      core1       101   100     0                 2.000   2.000   2.000         2.0
mapper               perception      core1        92    92     0                20.000  32.722  50.909        27.1
planner              navigation      core1        20    19     0                92.000 151.275 185.839        18.2
battery_monitor      navigation      core1       100    99    18                 0.500  39.682 186.339         0.5

core       load [%]  context switches
core0          27.1              5001
core1          47.8               734

topic                published  delivered  lost  dropped   latency [ms]: max   age [ms]: mean     max
/imu                       2000       2000     0        0                0.100            0.300   0.300
/pose                      2000       2000     0        0                0.020            2.000   2.000
/cmd_vel                    500        500     0        0                0.100            3.603   4.099
/scan                       100         92     8        0                0.200            2.200   2.200

chain                readings  ends   latency [ms]: mean     p95     max   age [ms]: mean     p95     max
imu_to_motors             2000   500              11.099  18.894  19.099            3.603   4.053   4.099
```

- **`core0`, the real-time side, is on time.** The motors act on data that is 4.1 ms old at most.
- **`battery_monitor` is late 18 times**, although it needs only 0.5 ms and its core is half idle.
  Its process has one thread, so it waits for the whole of the planner's job. With
  `"executor": "THREAD_PER_TASK"` for `navigation`, one line of the file, it would not.
- **The mapper ran 92 times for 100 scans**: `/scan` loses a message in ten, on average, and a task
  woken by messages does not run for one that is lost.

A mistake in the file stops the program with a message that names the entry. With `"perido"` for the
controller's period:

```
stack file: task controller takes no key "perido"; it takes name, process, type, period, offset, triggers, deadline, priority, execution, subscribes, publishes
```

## Summary

- A stack file needs `cores`, `processes` and `tasks`; the rest is optional.
- A task's code is registered in C++ under a name, and the file uses the name as `"type"`.
- What a stack does in time can be tried out by editing the file, before the code exists.

\ref bitsim_example_end_to_end_latency compares three stack files, and
\ref bitsim_example_simulated_and_real runs one for real.

## The files

\include stack_template.json

\include robot_stack.json

## The code

\include hello_world_stack_file.cpp
