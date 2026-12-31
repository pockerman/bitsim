\page bitsim_example_hello_world_topics Hello world: publishing and subscribing on a topic

In the hello world examples so far the tasks had nothing to say to each other. Here they do: a talker
publishes messages on a **topic**, a named channel, and two other tasks subscribe to it. A task knows
the topic's name and the type of its messages, not who is at the other end.

## What it introduces

| Piece | What it is | Here |
| ----- | ---------- | ---- |
| \ref bitsim::runtime::TopicConfig "TopicConfig" | a topic: its name, how many messages a subscriber queues, and how long they take to arrive | `/hello`: 10 messages, 1 ms |
| `StackSimulation::add_topic()` | creates the topic | called once |
| \ref bitsim::runtime::Publisher "Publisher", `advertise()` and `publish()` | what a task publishes with | `TalkerTask` |
| \ref bitsim::runtime::Subscription "Subscription", `subscribe()` | what a task receives with | `ListenerTask`, `LoggerTask` |
| `latest()` and `take()` | read the newest message, or all those queued since the last read | the listener, the logger |
| `TaskConfig::triggers` | the topics whose messages release a job of the task | the listener |

## Creating a topic

A topic is a `TopicConfig` given to the simulation:

```cpp
TopicConfig topic;
topic.name = "/hello";
topic.depth = 10;                // the messages a subscriber queues
topic.same_core_latency = 0.001; // the time a message takes to another process on the core [s]
sim.add_topic(topic);
```

A topic that a task uses and that is not added has the defaults: a depth of 10, and no
latency.

## Publishing

A task advertises the topic in `setup()`, with the type of its messages, and publishes in `run()`:

```cpp
void TalkerTask::setup(TaskContextBase &context)
{
    hello_ = context.advertise<std::string>("/hello"); // a Publisher<std::string>
}

void TalkerTask::run(TaskContextBase &context)
{
    context.publish(hello_, std::string("Hello world"));
}
```

The message leaves when the job finishes, not when it calls `publish()`.

## Subscribing

A task subscribes in `setup()`, with the same type, and reads in `run()`:

```cpp
void ListenerTask::setup(TaskContextBase &context)
{
    hello_ = context.subscribe<std::string>("/hello"); // a Subscription<std::string>
}

void ListenerTask::run(TaskContextBase &context)
{
    if (const auto message = context.latest(hello_)) // empty if no message has come yet
        std::cout << message->value();
}
```

Subscribing does not say when the task runs. That is in its configuration, and the two subscribers
differ in it:

- the **listener** has `task.triggers = {"/hello"}`: each message that arrives releases a job;
- the **logger** has a period and an offset: it runs at 35 ms, whatever has come, and reads with
  `take()` all that is queued.

## How to run

```
./hello_world_topics
```

The output:

```
0 ms, talker: publishes 'Hello world 0'
2 ms, listener: 'Hello world 0', stamped 0 ms
10 ms, talker: publishes 'Hello world 1'
12 ms, listener: 'Hello world 1', stamped 10 ms
20 ms, talker: publishes 'Hello world 2'
22 ms, listener: 'Hello world 2', stamped 20 ms
30 ms, talker: publishes 'Hello world 3'
32 ms, listener: 'Hello world 3', stamped 30 ms
35 ms, logger: 'Hello world 0' 'Hello world 1' 'Hello world 2' 'Hello world 3'

t [ms]            0         10        20        30
talker (core0)    #.........#.........#.........#........
listener (core0)  ..#.........#.........#.........#......
logger (core0)    ...................................#...
```

- **The listener starts 2 ms after the talker**: the talker's job runs for 1 ms, and only then does
  its message leave, which takes 1 ms to arrive. The message's stamp is when the talker's job
  started, so the listener can tell that the data is 2 ms old.
- **The logger gets all four messages**, although the listener has read them. Each subscriber has a
  queue of its own: reading a message does not take it from another.
- **In the chart** a column is 1 ms: `#` is running, `.` sleeping. The listener sleeps until a message
  wakes it.

## Summary

- A topic is created with a `TopicConfig` and `add_topic()`.
- A task advertises or subscribes in `setup()`, and publishes or reads in `run()`.
- `latest()` is for a task that needs only the newest value, such as a controller; `take()` for one
  that needs every message, such as an estimator.
- A subscriber runs on its own period, or is woken by the messages.

\ref bitsim_example_messages_and_clocks continues with an IMU, an estimator, a controller and a
planner on topics, and a clock for each process.

## The code

\include hello_world_topics.cpp
