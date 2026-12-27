\page bitsim_example_simulated_and_real The same stack, simulated and run for real

The examples before this one simulate a robot's software: how long a job takes is written in the
stack file. This one runs the same stack file **for real**, on threads of your computer, with a
\ref bitsim::runtime::StackRunner "StackRunner", measures how long the jobs took, and gives those
times back to the simulation. It needs no robot: nothing here is specific to one.

The stack: an IMU driver every 5 ms and a motor driver in one process, a thread each; an estimator,
woken by each reading, a planner every 100 ms and a controller every 20 ms in another, all on one
thread. So a long job of the planner delays the estimator and the controller. The tasks compute for
real, products of matrices whose sizes the stack file gives. Three runs of 5 s:

1. simulated, with the execution times guessed in the stack file;
2. run for real;
3. simulated, with the execution times measured in run 2.

## What it introduces

| Piece | What it is | Here |
| ----- | ---------- | ---- |
| \ref bitsim::runtime::StackRunner "StackRunner" | runs a stack for real: each task's code on its thread, in real time, with the same report as a simulation | run 2, `from_json()` on the stack the simulations read |
| \ref bitsim::runtime::TaskStats "TaskStats" `execution_times` | the time each job had the CPU: measured in a real run, given by the model in a simulated one | what run 3 takes from run 2 |
| \ref bitsim::runtime::SampledExecutionTime "SampledExecutionTime", `"samples"` | replays measured times, in order | each task's `"execution"` in run 3 |

## How to run

```
./simulated_and_real
./simulated_and_real --config my_run.json
```

`simulated_and_real.json` holds the seed, how long each run lasts, the stack file, found next to
it, and the CSV files the traces go to; `simulated_and_real_stack.json` the stack. The example takes
as long as its real run, 5 s: the simulated ones take milliseconds. The numbers of run 2, and so
of run 3, depend on your computer and change from run to run. Those here are from a laptop with 8
cores, which had little else to do.

The code is in three files: `simulated_and_real_config.h` reads the configuration;
`simulated_and_real_tasks.h` holds the task type `"work"`; `simulated_and_real.cpp` does the three
runs and compares them. After each run's summary it prints:

```
task            run                             execution: mean   response: median     p95     max
imu_driver      1. Simulated, guessed times               0.100              0.100   0.100   0.100
imu_driver      2. Run for real                           0.016              0.185   0.283   1.871
imu_driver      3. Simulated, measured times              0.016              0.016   0.023   0.046
estimator       1. Simulated, guessed times               1.000              1.000  17.900  21.900
estimator       2. Run for real                           0.111              0.231   8.284  14.489
estimator       3. Simulated, measured times              0.111              0.121   8.259  14.409
planner         1. Simulated, guessed times              20.000             20.000  20.000  20.000
planner         2. Run for real                          11.315             11.920  13.362  14.394
planner         3. Simulated, measured times             11.315             11.731  13.160  14.225
controller      1. Simulated, guessed times               1.000              1.000  21.000  21.000
controller      2. Run for real                           0.116              0.349  12.341  14.514
controller      3. Simulated, measured times              0.116              0.125  12.103  14.336
motor_driver    1. Simulated, guessed times               0.100              0.100   0.100   0.100
motor_driver    2. Run for real                           0.016              0.123   0.157   0.214
motor_driver    3. Simulated, measured times              0.016              0.016   0.024   0.048

chain imu_to_motors             latency: median     p95     max   age: median
1. Simulated, guessed times              16.000  36.000  41.000         6.000
2. Run for real                          15.236  28.447  34.397         5.267
3. Simulated, measured times             15.120  28.231  34.336         5.125
```

The guesses were too long, those of the short tasks by 6 to 9 times. With the measured times, the
simulation gives what the threads did where the stack itself decides it: the controller's 95th
percentile, 12.1 ms against 12.3, is its wait for the planner, and the chain's latency is within
1 % of the real one.

It does not give what the operating system adds. A sleeping thread wakes 0.1 to 0.2 ms after its
time, or its message, and now and then later: 1.9 ms at worst here. So the drivers, whose work
takes 0.016 ms, take 0.12 to 0.19 ms to respond in run 2 and 0.016 ms in run 3.

## What is real, and what is not yet

- All the stack's processes run as threads of this one program, and messages between them are
  queues in memory: the topics' latencies in a stack file are the simulation's only.
- The cores, policies and priorities of the stack file are not applied: the operating system runs
  the threads on any core. The report's cores are the stack's.
- Every process reads the computer's clock, so the clock errors in a stack file are the
  simulation's only.

## Summary

- A StackRunner runs the stack file, and the tasks, of a StackSimulation without changing them.
- It measures the jobs' execution times, and SampledExecutionTime replays them: measure once, then
  try other periods, threads and priorities in the simulation.
- Calibrated so, the simulation predicts the waits the stack causes; not the time the operating
  system takes to wake a thread.

## The code

<div class="tabbed">

- <b class="tab-title">simulated_and_real.cpp</b>
  \include simulated_and_real.cpp
- <b class="tab-title">simulated_and_real_config.h</b>
  \include simulated_and_real_config.h
- <b class="tab-title">simulated_and_real_tasks.h</b>
  \include simulated_and_real_tasks.h
- <b class="tab-title">simulated_and_real.json</b>
  \include simulated_and_real.json
- <b class="tab-title">simulated_and_real_stack.json</b>
  \include simulated_and_real_stack.json

</div>
