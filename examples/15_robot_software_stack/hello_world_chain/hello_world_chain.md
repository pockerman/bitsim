\page bitsim_example_hello_world_chain Hello world: a chain, its latency and its data age

In \ref bitsim_example_hello_world_topics a message went from one task to another. On a robot the data
goes further: from a sensor, through a controller, to a motor. Such a path is a **chain** of topics,
and this example measures how long the data takes along it. The same three tasks run three times;
only the moment the controller is released changes.

## What it introduces

| Piece | What it is | Here |
| ----- | ---------- | ---- |
| \ref bitsim::runtime::ChainConfig "ChainConfig" | a chain: its name, and its topics in the order the data goes through them | `/reading`, `/command` |
| `StackSimulation::add_chain()` | asks the simulation to follow the chain | called once |
| \ref bitsim::runtime::ChainStats "ChainStats" | what was measured, from `StackReport::chain()` | the latency and the age |

The chain is declared, and the tasks do not know of it:

```cpp
ChainConfig chain;
chain.name = "sensor_to_motor";
chain.topics = {"/reading", "/command"};
sim.add_chain(chain);
```

## The two measures

- The **end-to-end latency** belongs to a reading: the time from the reading to the first command that
  acts on it, or on a newer one. It says how long the robot takes to react.
- The **data age** belongs to a command: how old the reading behind it is when the motor reads the
  command. It says how old the data is that the robot acts on.

## The tasks

| Task | Released | Execution time | Reads | Publishes |
| ---- | -------- | -------------- | ----- | --------- |
| `sensor` | every 10 ms | 1 ms | | `/reading` |
| `controller` | differs between the runs | 2 ms | the newest `/reading` | `/command` |
| `motor` | by each `/command` | 1 ms | `/command` | |

A message takes 1 ms to arrive. With no waiting at all, a reading would reach the motor after the
sensor's 1 ms, a message, the controller's 2 ms and another message: 1 + 1 + 2 + 1 = 5 ms.

## How to run

```
./hello_world_chain
```

The output:

```
1. The controller every 20 ms, with the sensor
24 ms: the motor acts on 'hello 1'
44 ms: the motor acts on 'hello 3'
sensor: R = 1 ms
controller: R = 3 ms
motor: R = 1 ms
end-to-end latency: mean 19, max 24 ms
data age: mean 14, max 14 ms
t [ms]              20        30        40
sensor (core0)      #.........#.........#.........
controller (core0)  -##.................-##.......
motor (core0)       ....#...................#.....

2. The controller every 20 ms, 2 ms after the sensor
5 ms: the motor acts on 'hello 0'
25 ms: the motor acts on 'hello 2'
45 ms: the motor acts on 'hello 4'
sensor: R = 1 ms
controller: R = 2 ms
motor: R = 1 ms
end-to-end latency: mean 9, max 15 ms
data age: mean 5, max 5 ms
t [ms]              20        30        40
sensor (core0)      #.........#.........#.........
controller (core0)  ..##..................##......
motor (core0)       .....#...................#....

3. The controller woken by each reading
5 ms: the motor acts on 'hello 0'
15 ms: the motor acts on 'hello 1'
25 ms: the motor acts on 'hello 2'
35 ms: the motor acts on 'hello 3'
45 ms: the motor acts on 'hello 4'
55 ms: the motor acts on 'hello 5'
sensor: R = 1 ms
controller: R = 2 ms
motor: R = 1 ms
end-to-end latency: mean 5, max 5 ms
data age: mean 5, max 5 ms
t [ms]              20        30        40
sensor (core0)      #.........#.........#.........
controller (core0)  ..##........##........##......
motor (core0)       .....#.........#.........#....
```

In the charts a column is 1 ms: `#` is running, `-` ready and waiting for the core, `.` sleeping.

- **1. The controller every 20 ms, with the sensor.** At 20 ms both are released, and the sensor runs
  first. The controller starts at 21 ms, but the reading of 20 ms only arrives at 22, so it uses the
  one of 10 ms, `hello 1`. The motor reads the command at 24 ms: the data is 14 ms old. The reading of
  0 ms, `hello 0`, is never used. The first command to act on a newer one is that of 24 ms, so its
  latency is 24 ms.
- **2. The controller 2 ms after the sensor.** The new reading has just arrived, and the data is 5 ms
  old, the shortest it can be. But only every second reading is used: that of 10 ms waits for the
  command at 25 ms, a latency of 15 ms.
- **3. The controller woken by each reading.** No reading waits: the latency and the age are both 5 ms.
  The price is that the controller runs twice as often.

The response times hardly change, and do not show any of this. In the first run they add up to
1 + 3 + 1 = 5 ms, and the two messages to 2 ms, yet the data is 14 ms old and a reading takes up to
24 ms. The rest is time in which the data waits for a task to be released, which belongs to no
task's response time.

## Summary

- A chain is a path of topics, declared with a `ChainConfig` and `add_chain()`.
- The end-to-end latency says how long the robot takes to react, the data age how old the data is that
  it acts on. A chain can have fresh data and still react late.
- When a task is released can matter more than how fast it computes.

\ref bitsim_example_end_to_end_latency measures a longer chain, from an IMU to the motors, on two cores
and with execution times that vary.

## The code

\include hello_world_chain.cpp
