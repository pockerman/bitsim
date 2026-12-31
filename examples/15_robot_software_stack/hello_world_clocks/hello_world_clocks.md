\page bitsim_example_hello_world_clocks Hello world: clocks that disagree, and synchronising them

In \ref bitsim_example_hello_world_topics every message carried a **stamp**, the time it was produced.
That time is read on the clock of the process that sent it, and on a robot with several computers no
two clocks agree. In this example a talker's clock is wrong, a listener is misled by its stamps, and
NTP puts the clock right, almost.

## What it introduces

| Piece | What it is | Here |
| ----- | ---------- | ---- |
| \ref bitsim::runtime::ClockConfig "ClockConfig" | the clock of a process: its offset, its drift, and the noise on its readings; a perfect clock by default | the talker's: 20 ms behind, 1000 ppm slow |
| `Message::stamp` | the publisher's clock when its job produced the message | what the listener has |
| `Message::origin` | the true time the data behind the message was produced, which only a simulation knows | what the listener is checked against |
| \ref bitsim::runtime::ClockSyncRequestTask "ClockSyncRequestTask", \ref bitsim::runtime::ClockSyncServerTask "ClockSyncServerTask", \ref bitsim::runtime::ClockSyncClientTask "ClockSyncClientTask" | the three tasks of NTP over topics: ask for the time, answer, and correct the clock | runs 4 to 6 |

## A clock that is wrong

A process's clock reads, at the true time \f$t\f$,

\f[
c(t) = c_0 + (1 + \rho)\,t,
\f]

with an **offset** \f$c_0\f$, what it reads at \f$t = 0\f$, and a **drift** \f$\rho\f$, how much
faster than the true time it runs, given in parts per million (ppm). Both are in the process's
configuration:

```cpp
process.clock.offset = -0.02;      // 20 ms behind
process.clock.drift_ppm = -1000.0; // slow: it loses 1 ms every second
```

The drift is exaggerated, to show within seconds. The crystal of a real computer drifts by tens to
hundreds of ppm.

The talker sends a message every second, and each takes 2 ms. The listener computes the age of a
message as its own clock minus the stamp. Its own clock is perfect.

## How NTP corrects it

Every second the talker's process, the client, asks the listener's, the server, for the time:

| Time | Read when | On the clock of |
| ---- | --------- | --------------- |
| \f$t_1\f$ | the request is sent | the client |
| \f$t_2\f$ | the request arrives | the server |
| \f$t_3\f$ | the answer is sent | the server |
| \f$t_4\f$ | the answer arrives | the client |

If the request and the answer take as long, the server's clock is ahead of the client's by

\f[
\theta = \frac{(t_2 - t_1) + (t_3 - t_4)}{2},
\f]

and the client steps its clock by \f$\theta\f$. With `correct_rate`, it also takes the offset that has
built up since the last step for the drift, and corrects the rate of its clock.

## How to run

```
./hello_world_clocks
```

The output, a column for each message, and in the last three runs for each round of NTP:

```
1. A perfect clock
  true age [ms]:          2.0   2.0   2.0   2.0   2.0
  computed age [ms]:      2.0   2.0   2.0   2.0   2.0
2. 20 ms behind
  true age [ms]:          2.0   2.0   2.0   2.0   2.0
  computed age [ms]:     22.0  22.0  22.0  22.0  22.0
3. 20 ms behind, 1000 ppm slow
  true age [ms]:          2.0   2.0   2.0   2.0   2.0
  computed age [ms]:     22.5  23.5  24.5  25.5  26.5
4. As 3, NTP steps the clock
  true age [ms]:          2.0   2.0   2.0   2.0   2.0
  computed age [ms]:     22.5   2.5   2.5   2.5   2.5
  offset by NTP [ms]:       21.0   1.0   1.0   1.0
5. As 4, NTP corrects its rate too
  true age [ms]:          2.0   2.0   2.0   2.0   2.0
  computed age [ms]:     22.5   2.5   2.0   2.0   2.0
  offset by NTP [ms]:       21.0   1.0   0.0   0.0
6. As 5, the request takes 6 ms, the answer 2
  true age [ms]:          2.0   2.0   2.0   2.0   2.0
  computed age [ms]:     22.5   0.5   0.0   0.0   0.0
  offset by NTP [ms]:       23.0   1.0   0.0   0.0
```

- **1. A perfect clock**: the listener computes the true age.
- **2. An offset** is an error that stays the same: 20 ms, ten times the age itself. A listener that
  rejects data older than 10 ms would reject every message, although all of them are fresh.
- **3. A drift** is an error that grows, here by 1 ms every second.
- **4. NTP steps the clock.** The first message is sent before the first round, and is still wrong. The
  first round finds 21 ms: the offset of 20, and 1 ms of drift. From then on the clock loses 1 ms
  between two rounds, and each round finds it. The messages are sent half way, when it has lost 0.5.
- **5. NTP corrects the rate.** The second round finds 1 ms lost in a second, and the client makes its
  clock run faster by as much. The third round finds nothing left to correct.
- **6. A slow request.** The request takes 6 ms and the answer 2, but the formula takes them to be
  equal, and half of the difference, 2 ms, stays on the clock. The messages seem to arrive the moment
  they are sent. The client cannot tell: the offsets it measures are 0, as in run 5.

## Summary

- A process stamps its messages with its own clock, so an age computed from a stamp is wrong by the
  difference between two clocks.
- An offset is a constant error, a drift a growing one. Both are in `ProcessConfig::clock`.
- NTP steps out the offset, and can correct the drift. What it cannot see is a request and an answer
  that take different times: half the difference stays.

\ref bitsim_example_clock_sync continues with a camera on a computer of its own, whose images are
paired with the wrong IMU readings until its clock is synchronised.

## The code

\include hello_world_clocks.cpp
