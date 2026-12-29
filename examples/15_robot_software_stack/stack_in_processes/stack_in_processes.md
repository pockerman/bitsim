\page bitsim_example_stack_in_processes A stack whose processes are processes

\ref bitsim_example_simulated_and_real ran a stack for real on the threads of one program. On a robot
the stack's processes are processes: one that crashes does not take the others with it, and what they
tell each other has to travel. This example runs the same stack that way, with a
\ref bitsim::runtime::StackLauncher "StackLauncher", measures what the messages take, gives that back
to the simulation, and makes a process crash. It needs no robot.

The stack: an IMU driver every 5 ms and a motor driver in the process `drivers`; an estimator, woken by
each reading, a planner every 100 ms and a controller every 20 ms in the process `autonomy`, all on one
thread. Two topics go from one process to the other, `/imu` and `/cmd_vel`. Four runs:

1. for real, with these messages over Unix sockets;
2. for real, over an MQTT broker;
3. for real, with an estimator that crashes after a second;
4. simulated, with the execution times and the latencies measured in run 1.

## What you need

Only run 2 needs something: bitsim built with MQTT and a broker, such as Mosquitto, at the
address in `stack_in_processes.json`; without one the example says so and goes on.

## What it introduces

| Piece | What it is | Here |
| ----- | ---------- | ---- |
| \ref bitsim::runtime::StackLauncher "StackLauncher" | starts a process of the operating system for each of the stack file's, together, and gives one report | runs 1 to 3 |
| `"transport"` | how the processes reach each other: `"unix_socket"`, or `"mqtt"`, the default | the stack file has the first; run 2 changes it |
| \ref bitsim::runtime::MessageRegistry "MessageRegistry" | how a type of message is written as bytes, and read | `register_message_type()`: the messages here are numbers |
| \ref bitsim::runtime::TopicStats "TopicStats" `latencies` | what each message took to arrive | measured in runs 1 and 2; run 4 takes the medians |

The processes are copies of this program, made when the launcher runs: that is why `main()` registers
the task and message types first. A stack with a robot also gives the launcher a function that makes
it, called in the process that uses it.

A copy has only the thread that made it, so the launcher refuses to run in a program with others. That is
why the simulation comes last. It computes the tasks' matrix products in this program, and where bitsim
is built with OpenMP, as with Chrono, Eigen spreads them over threads that stay.

## How to run

```
./stack_in_processes
./stack_in_processes --config my_run.json
```

`stack_in_processes.json` holds the seed, how long each run lasts, the stack file, found next to it,
the broker, which task crashes and at which job, and the CSV files the traces go to;
`stack_in_processes_stack.json` the stack. It takes about 12 s. The numbers of the real runs depend on
your computer and change from run to run. Those here are from a laptop with 8 cores, which had little
else to do, and Mosquitto as it is installed.

The code is in three files: `stack_in_processes_config.h` reads the configuration;
`stack_in_processes_tasks.h` holds the task type `"work"` and the message type;
`stack_in_processes.cpp` does the runs and compares them. After the summaries
of runs 1 and 2 it prints:

```
3. Processes, estimator crashes at job 200

The launcher stopped the other process, and this program goes on. It threw:
StackLauncher: process autonomy: was ended by signal 6, Aborted
```

and after that of run 4:

```
Latencies [ms]:

                run                               median      95%      max
/imu            1. Processes, Unix sockets         0.246    0.321    0.599
/imu            2. Processes, MQTT                11.055   27.717   34.473
/imu            4. Simulated, as measured in 1     0.246    0.246    0.246
/cmd_vel        1. Processes, Unix sockets         0.189    0.272    0.427
/cmd_vel        2. Processes, MQTT                 5.338    5.611    9.818
/cmd_vel        4. Simulated, as measured in 1     0.189    0.189    0.189
imu_to_motors   1. Processes, Unix sockets        15.405   28.932   34.430
imu_to_motors   2. Processes, MQTT                35.740   50.574   55.763
imu_to_motors   4. Simulated, as measured in 1    15.314   28.857   34.074
```

**Sockets.** A message takes about 0.2 ms, most of it to wake the thread that waits for it. The chain
from the IMU to the motors is no slower for it, in a stack whose tasks wait for each other for
milliseconds.

**MQTT.** 11 ms from the IMU, and the chain more than twice as slow. The broker holds small messages
back to send several together (Nagle's algorithm). With the line `set_tcp_nodelay true` in Mosquitto's
configuration, two runs of 3 s gave:

```
                                                  median      95%      max
/imu            as installed                      10.737   26.650   34.336
/imu            set_tcp_nodelay true               0.487    0.896    3.229
imu_to_motors   as installed                      35.348   50.264   56.240
imu_to_motors   set_tcp_nodelay true              15.590   27.272   35.742
```

So set it on a robot whose stack uses a broker.

**The simulation** of run 4 has one latency a topic, the median, and still gives the chain's latency
within 1 %, because the waits that make it are the stack's own. It does not have the rare long ones,
up to 0.6 ms here.

**The crash** ended the process `autonomy`, with its three tasks. The launcher noticed, stopped
`drivers`, and threw, saying which process and what ended it. On a robot this is where the motors
are stopped: the drivers' process ends in order, and destroys its robot.

## What it does not do

- It applies no scheduling: the operating system runs the processes on any core. A launcher given
  \ref bitsim::runtime::StackRunnerOptions "StackRunnerOptions" with `apply_scheduling` gives them the
  CPUs, policies and priorities of the stack file.
- It does not start a process again after a crash.
- The processes are on one computer, whose clock they share: the latencies are differences of its
  times.

## Summary

- A StackLauncher runs a stack file with a process for each of its processes, and reports as if it were
  one program, chains across processes included.
- What crosses a process has to be in the MessageRegistry, and takes time: 0.2 ms over a socket here, and
  0.5 or 11 ms over a broker, by one line of its configuration. Measure yours.
- The latencies measured go back into the stack file, for the simulation to try the next design with.

## The code

<div class="tabbed">

- <b class="tab-title">stack_in_processes.cpp</b>
  \include stack_in_processes.cpp
- <b class="tab-title">stack_in_processes_config.h</b>
  \include stack_in_processes_config.h
- <b class="tab-title">stack_in_processes_tasks.h</b>
  \include stack_in_processes_tasks.h
- <b class="tab-title">stack_in_processes.json</b>
  \include stack_in_processes.json
- <b class="tab-title">stack_in_processes_stack.json</b>
  \include stack_in_processes_stack.json

</div>
