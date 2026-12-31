\page bitsim_example_hello_world_scheduling_policies Hello world: the scheduling policies of a core

In \ref bitsim_example_hello_world_executors the executor decided which job a process's thread runs
next. This example is about the level below: which thread a core runs next, when more than one is
ready. Two hello world tasks, each in a process of its own, share one core, and run five times under
different scheduling policies.

## What it introduces

| Piece | What it is | Here |
| ----- | ---------- | ---- |
| `SchedulingPolicy::FIFO` | real time: the highest priority runs until it finishes or a higher one is ready; among equals, the one ready first | runs 1 and 5 |
| `SchedulingPolicy::ROUND_ROBIN` | real time: as `FIFO`, but threads of equal priority take turns, a time slice each | run 2 |
| `SchedulingPolicy::NORMAL` | what a process gets by default: a fair share of the core, after the real-time threads | runs 3, 4 and 5 |
| `ProcessConfig::nice` | the weight of a `NORMAL` thread: the lower the value, the larger its share | 5 for `hello_b` in run 4 |
| `CoreConfig::round_robin_slice` | the time slice of the `ROUND_ROBIN` threads | 3 ms |

## How it works

Each task has one job, which needs the core for 12 ms. Both are released at 0, but in the last run,
where `hello_b` is released at 4 ms. The core has 24 ms of work and is never idle, so it is done at
24 ms under every policy. The policy decides only who waits.

A policy matters only while more than one thread is ready on the core. Here there are two, one for
each process, so the policies of the processes decide.

The slice of `ROUND_ROBIN` is 100 ms by default, as in Linux. A job of 12 ms would finish within its
first slice, and the run would look like `FIFO`, so the example sets it to 3 ms.

## How to run

```
./hello_world_scheduling_policies
```

The output:

```
1. FIFO, equal priorities
Hello world from hello_a at 0 ms
Hello world from hello_b at 12 ms
hello_a: R = 12 ms
hello_b: R = 24 ms
t [ms]           0         10        20
hello_a (core0)  ############..................
hello_b (core0)  ------------############......

2. ROUND_ROBIN, equal priorities
Hello world from hello_a at 0 ms
Hello world from hello_b at 3 ms
hello_a: R = 21 ms
hello_b: R = 24 ms
t [ms]           0         10        20
hello_a (core0)  ###---###---###---###.........
hello_b (core0)  ---###---###---###---###......

3. NORMAL, equal nice values
Hello world from hello_a at 0 ms
Hello world from hello_b at 3 ms
hello_a: R = 24 ms
hello_b: R = 21 ms
t [ms]           0         10        20
hello_a (core0)  ###------######------###......
hello_b (core0)  ---######------######.........

4. NORMAL, hello_b at nice 5
Hello world from hello_a at 0 ms
Hello world from hello_b at 4.52097 ms
hello_a: R = 16.4371 ms
hello_b: R = 24 ms
t [ms]           0         10        20
hello_a (core0)  #####--#####-###..............
hello_b (core0)  -----##-----#---########......

5. hello_a NORMAL, hello_b FIFO and 4 ms later
Hello world from hello_a at 0 ms
Hello world from hello_b at 4 ms
hello_a: R = 24 ms
hello_b: R = 12 ms
t [ms]           0         10        20
hello_a (core0)  ####------------########......
hello_b (core0)  ....############..............
```

In the charts a column is 1 ms: `#` is running, `-` ready and waiting for the core, `.` sleeping.

- **1. `FIFO`** does not share the core between equals. Both jobs are ready at 0, `hello_a` is first,
  and `hello_b` waits for all 12 ms of it.
- **2. `ROUND_ROBIN`** takes turns of 3 ms. `hello_b` starts at 3 ms instead of 12, but does not finish
  any earlier, and `hello_a` finishes 9 ms later than under `FIFO`: taking turns lets every job start
  early, not finish early.
- **3. `NORMAL`** shares the core too, by a different rule: the thread that has run least goes next.
  The two share a period of 6 ms (`CoreConfig::normal_latency`), so a slice is 3 ms. After 6 ms they
  have run equally long, and `hello_b`, which has the core, keeps it for another slice; so most turns
  are of 6 ms, and here it is `hello_b` that finishes first.
- **4. `nice`** changes the shares. Nice 0 weighs 1024 and nice 5 weighs 335, as in Linux, so
  `hello_a` has \f$1024 / (1024 + 335) = 75\f$ % of each period, a slice of 4.52 ms, and `hello_b` the
  other 1.48. `hello_a` finishes at 16.4 ms instead of 24. `hello_b` still runs in between: a nice
  value is a share, not a priority.
- **5. Real time before `NORMAL`**: `hello_b` is `FIFO`, and preempts `hello_a` the moment it is
  released. It responds in its own 12 ms, and `hello_a` gets the core back only when it is done. Any
  real-time priority would do, even the lowest.

## Summary

- The executor chooses the next job of a thread; the scheduling policy chooses the next thread of a
  core, when more than one is ready.
- `FIFO` runs a job to its end unless a higher priority is ready; `ROUND_ROBIN` adds turns among
  equals; `NORMAL` shares the core by weight.
- A real-time thread always runs before a `NORMAL` one. That is what a control loop needs, and why a
  real-time thread that never sleeps starves the others.

\ref bitsim_example_task_scheduling continues with three tasks and what their priorities decide, and
\ref bitsim_example_processes_and_policies uses the policies on a robot's tasks.

## The code

\include hello_world_scheduling_policies.cpp
