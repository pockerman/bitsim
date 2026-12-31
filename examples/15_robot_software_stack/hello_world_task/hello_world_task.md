\page bitsim_example_hello_world_task Hello world: a task, its response time and its deadline

This example defines the smallest task there is, `HelloWorldTask`, which prints a line, and runs it on
a simulated core every 0.5 s. A second, more urgent task wants the core at the same moments, so every
job of `HelloWorldTask` has to wait. The example shows how long, and when that makes a job miss its
deadline.

## What it introduces

| Piece | What it is | Here |
| ----- | ---------- | ---- |
| \ref bitsim::runtime::TaskBase "TaskBase" | a task's code: `run()` is what one job does | `HelloWorldTask`, `UrgentTask` |
| \ref bitsim::runtime::TaskConfig "TaskConfig" | when the task runs: its process, period, execution time and deadline | every 0.5 s |
| \ref bitsim::runtime::ProcessConfig "ProcessConfig" | where the task runs: its core, scheduling policy and priority | two real-time processes on `core0` |
| \ref bitsim::runtime::ConstantExecutionTime "ConstantExecutionTime" | every job needs the core for the same time | 10 ms and 4 ms |
| \ref bitsim::runtime::StackSimulation "StackSimulation" | runs the tasks on the simulated core | 1.9 s, four jobs of each task |
| \ref bitsim::runtime::StackReport "StackReport" | what happened: the statistics of each task, and a chart | the response time and the missed deadlines |

## How it works

Both tasks release a job at 0, 0.5, 1 and 1.5 s. The urgent process has priority 20 and the hello
world process 10, so the urgent job gets the core first, for its 4 ms. Only then does the hello world
job start, and it needs the core for \f$C = 10\f$ ms. Its response time, from release to finish, is

\f[
R = 4 + 10 = 14 \text{ ms}.
\f]

A job misses its deadline \f$D\f$ if \f$R > D\f$. The example runs the same stack twice, with
\f$D = 20\f$ ms and with \f$D = 10\f$ ms.

## How to run

```
./hello_world_task
```

The output:

```
Deadline 20 ms
Hello world from job 0 at 0.004 s
Hello world from job 1 at 0.504 s
Hello world from job 2 at 1.004 s
Hello world from job 3 at 1.504 s
R = 14 ms, deadlines missed: 0 of 4
t [ms]               500       510
urgent (core0)       ####................
hello_world (core0)  ----##########......

Deadline 10 ms
Hello world from job 0 at 0.004 s
Hello world from job 1 at 0.504 s
Hello world from job 2 at 1.004 s
Hello world from job 3 at 1.504 s
R = 14 ms, deadlines missed: 4 of 4
t [ms]               500       510
urgent (core0)       ####................
hello_world (core0)  ----######!###......
```

- **Each line is printed 4 ms after the job's release**, when the job starts: its code runs then, and
  its execution time follows.
- **In the chart**, a column is 1 ms: `#` is running, `-` waiting for the core, `.` sleeping and `!` a
  missed deadline. The second job is released at 500 ms, waits for 4 ms and runs for 10.
- **With a deadline of 20 ms** no job is late. **With 10 ms** every job is: the `!` is at 510 ms, and
  the job carries on to its end, at 514 ms. A missed deadline is recorded, but does not stop the job.

## Summary

- A task is a class with a `run()`; its period, process, execution time and deadline are in its
  configuration, so they change without touching its code.
- The response time is the execution time plus the time spent waiting for the core.
- A job misses its deadline when its response time is longer than the deadline.

\ref bitsim_example_task_scheduling continues with three tasks and what their priorities decide.

## The code

\include hello_world_task.cpp
