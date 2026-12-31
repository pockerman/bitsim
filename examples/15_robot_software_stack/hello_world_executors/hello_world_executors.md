\page bitsim_example_hello_world_executors Hello world: the two executors of a process

In \ref bitsim_example_hello_world_task each task had a process of its own. This example puts the two
tasks in one process, and runs them under each of the two executors a process can have: one thread
for all its tasks, or a thread for each. The tasks are the same in both runs, but the urgent one
meets its deadline only in the second.

## What it introduces

| Piece | What it is | Here |
| ----- | ---------- | ---- |
| \ref bitsim::runtime::Executor "Executor" | how a process runs its tasks on its threads | the only setting of the process that changes |
| `Executor::SINGLE_THREADED` | one thread, one job at a time, in the order the jobs were released: the default executor of ROS 2 | the first run |
| `Executor::THREAD_PER_TASK` | a thread for each task, scheduled on its own: the default of a `ProcessConfig` | the second run |
| `TaskConfig::priority` | a priority for the task's own thread | 20 for the urgent task, in the second run |
| `TaskConfig::offset` | when the task's first job is released | 4 ms for the urgent task |

## How it works

Both tasks are periodic, every 0.5 s, in a real-time (`FIFO`) process of priority 10 on `core0`:

| Task | Released at | Execution time | Deadline |
| ---- | ----------- | -------------- | -------- |
| `hello_world` | 0, 500 ms | 10 ms | 20 ms |
| `urgent` | 4, 504 ms | 4 ms | 6 ms |

So the urgent job is always released while the hello world job is running, with 6 ms of it left. The
executor decides what happens next.

- **`SINGLE_THREADED`**: the process's thread finishes the job it is running before it takes the next.
  The urgent job waits for those 6 ms, then runs for 4: \f$R = 6 + 4 = 10\f$ ms, more than its
  deadline of 6 ms. The hello world job is not disturbed: \f$R = 10\f$ ms.
- **`THREAD_PER_TASK`**: the urgent task's thread has priority 20 and the hello world task's thread
  that of the process, 10. The core preempts the hello world job at once: \f$R = 4\f$ ms for the urgent
  job, and \f$R = 10 + 4 = 14\f$ ms for the hello world one.

Only the second run gives the urgent task a priority. A single thread has a single priority, the
process's, so a task's own priority would mean nothing there, and `add_task()` throws
`std::invalid_argument` for it.

## How to run

```
./hello_world_executors
```

The output:

```
SINGLE_THREADED
Hello world from job 0 at 0 s
Urgent work from job 0 at 0.01 s
Hello world from job 1 at 0.5 s
Urgent work from job 1 at 0.51 s
hello_world: R = 10 ms, deadlines missed: 0 of 2
urgent: R = 10 ms, deadlines missed: 2 of 2
t [ms]               500       510
urgent (core0)       ....------!###......
hello_world (core0)  ##########..........

THREAD_PER_TASK
Hello world from job 0 at 0 s
Urgent work from job 0 at 0.004 s
Hello world from job 1 at 0.5 s
Urgent work from job 1 at 0.504 s
hello_world: R = 14 ms, deadlines missed: 0 of 2
urgent: R = 4 ms, deadlines missed: 0 of 2
t [ms]               500       510
urgent (core0)       ....####............
hello_world (core0)  ####----######......
```

- **Each line is printed when its job starts.** The urgent job starts at 10 ms with one thread, when
  the hello world job is done, and at 4 ms, its release, with a thread of its own.
- **In the first chart** the urgent job waits (`-`) from 504 to 510 ms, and its deadline passes (`!`)
  as it starts.
- **In the second chart** the waiting has moved to the hello world job: it runs for 4 ms, waits for 4
  while the urgent job runs, then runs its last 6. It can afford to: its deadline is 20 ms.

## Summary

- `SINGLE_THREADED` runs a process's jobs one after the other: simple, and no two tasks of the
  process ever interleave, but a long job delays every other task, however urgent.
- `THREAD_PER_TASK` lets an urgent task preempt a long one of the same process, if its priority is
  higher. The price is that a job can be interrupted halfway, so on a real computer data that the
  tasks share needs protecting.

\ref bitsim_example_task_scheduling continues with three tasks and what their priorities decide, and
\ref bitsim_example_processes_and_policies uses the executors on a robot's tasks.

## The code

\include hello_world_executors.cpp
