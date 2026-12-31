\page bitsim_example_hello_world_for_real Hello world: a stack for real

The hello world examples so far simulated their stacks. The same stack file and the same tasks can also run
**for real**, on your computer and in real time, with the same report at the end. This example does both. A
talker says hello every 20 ms, and a listener in another process computes for each message. The stack file
guesses that the listener needs 1 ms. The real runs show how long it does.

## What it introduces

| Piece | What it is | Here |
| ----- | ---------- | ---- |
| \ref bitsim::runtime::StackRunner "StackRunner" | runs a stack on threads of this program | run 2 |
| \ref bitsim::runtime::StackLauncher "StackLauncher" | runs each process of a stack as a process of the computer | run 3 |
| \ref bitsim::runtime::MessageRegistry "MessageRegistry" | how a type of message is written, to go from one process to another | `Hello` |
| \ref bitsim::runtime::TaskStats "TaskStats" `execution_times` | how long each job computed: measured in a real run | given back to the simulation in run 4 |

## Three ways to run a stack file

```cpp
StackSimulation::from_json(stack, StackContext{}, StackSimulationOptions{}).run(DURATION);

StackRunner::from_json(stack, StackContext{}, StackRunnerOptions{})->run(DURATION);

StackLauncher::from_json(stack).run(DURATION);
```

What is real differs:

| | `StackSimulation` | `StackRunner` | `StackLauncher` |
| --- | --- | --- | --- |
| The time a job computes | the stack file's | measured | measured |
| The latency of a message between processes | the stack file's | none to speak of: messages stay in memory | measured |
| The stack's processes | simulated | threads of this program | processes of the computer |

A `StackLauncher` needs two things more:

- **a transport**, how the messages travel: `"transport": {"type": "unix_socket"}` in the stack file. Without
  it, it is MQTT, which needs a broker;
- **the types of the messages that cross processes**, registered by name. `Hello` writes itself as JSON and
  reads itself back:

```cpp
struct Hello
{
    std::string text;

    json to_json() const { return {{"text", text}}; }
    static Hello from_json(const json &value) { return {value.at("text").get<std::string>()}; }
};

MessageRegistry::register_type<Hello>("hello");
```

It starts the processes as copies of this program, which must have no other threads at that moment.

## How to run

```
./hello_world_for_real
```

It takes 4 s, 2 for each real run. The output on a laptop with 8 cores; runs 2 to 4 are different on your
computer, and each time:

```
The listener, times in ms             jobs   computes: mean   response: max   late   latency of /hello: median
1. simulated, guessed time             100            1.000           1.000      0                        0.500
2. for real, on threads                100            4.860           7.488      0                        0.001
3. for real, as processes              100            4.425          27.298      2                        0.209
4. simulated, times measured in 2      100            4.860           7.331      0                        0.500
```

- **The guess was wrong.** The listener computes for more than 4 ms, not 1. The simulation of run 1 is exact,
  but about a stack that does not exist.
- **Real times vary.** In run 3 one job took 27 ms to finish, and two missed their deadline of 10 ms. In other
  runs of the example none did. Other programs share the computer.
- **Only run 3 measures the latency**: 0.2 ms from one process to the other, where the stack file says 0.5.
- **Run 4 simulates the real stack.** Its execution times are those of run 2, replayed:

```cpp
task["execution"] = {{"samples", measured.task("listener").execution_times}};
```

  The longest response is now close to the real one. In this simulation another period, core or priority
  can be tried in milliseconds.

### The Gantt charts

Each run writes its trace to a CSV file. `plot_traces.py`, next to the example, draws the first 0.1 s of the
four with `bitsim.stack_trace`, from bitsim's Python package. It needs matplotlib:

```
python plot_traces.py <directory of the CSV files>
```

![The four runs: the messages of the talker, and the jobs of the listener](hello_world_for_real.png)

The listener's jobs in panel 4 are as long as those in panel 2, job by job, and those of panel 1 are too short.
In a real run a bar goes from the start of a job to its end: the trace does not show when the operating system
interrupted it. The late jobs of run 3 come after the part drawn.

Measure on the computer that the stack will run on: the times of a laptop are not those of a robot's board.

## Summary

- The same stack file and tasks can be simulated, run on threads, or run as processes.
- Run for real to measure, and simulate with what was measured to try things out.
- On threads the tasks run at the same time: what they share, other than topics, needs a lock.

\ref bitsim_example_simulated_and_real compares a simulated and a real run of a larger stack, and
\ref bitsim_example_stack_in_processes runs one as processes, over Unix sockets and MQTT.

## The stack file

\include hello_world_for_real.json

## The code

\include hello_world_for_real.cpp

\include plot_traces.py
