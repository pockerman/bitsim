// Tests of StackRunner: a stack run for real, on threads. What the operating system decides, how
// late a thread wakes, is not tested: the tests check what must hold on a computer however busy.

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/execution_time_models.h"
#include "bitsim/runtime/plant_base.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_runner.h"
#include "bitsim/runtime/stack_simulation.h"
#include "bitsim/runtime/task_base.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <pthread.h>
#include <sched.h>
#include <sys/resource.h>

namespace
{

using bitsim::int_t;
using bitsim::real_t;
using bitsim::uint_t;
using bitsim::runtime::ChainConfig;
using bitsim::runtime::ClockCorrection;
using bitsim::runtime::ConstantExecutionTime;
using bitsim::runtime::CoreConfig;
using bitsim::runtime::Executor;
using bitsim::runtime::PlantBase;
using bitsim::runtime::ProcessConfig;
using bitsim::runtime::Publisher;
using bitsim::runtime::SchedulingPolicy;
using bitsim::runtime::StackContext;
using bitsim::runtime::StackReport;
using bitsim::runtime::StackRunner;
using bitsim::runtime::StackRunnerOptions;
using bitsim::runtime::StackSimulation;
using bitsim::runtime::StackSimulationOptions;
using bitsim::runtime::Subscription;
using bitsim::runtime::TaskBase;
using bitsim::runtime::TaskConfig;
using bitsim::runtime::TaskContextBase;
using bitsim::runtime::TopicConfig;
using bitsim::runtime::TraceEvent;
using bitsim::runtime::TraceEventType;
using json = nlohmann::json;

const auto TOLERANCE = 1.0e-9;

// Calls a function at every job
class CallTask final : public TaskBase
{
  public:
    explicit CallTask(std::function<void(TaskContextBase &)> call) : call_(std::move(call)) {}

    void run(TaskContextBase &context) override { call_(context); }

  private:
    std::function<void(TaskContextBase &)> call_;
};

// Publishes the number of its job
class CountTask final : public TaskBase
{
  public:
    explicit CountTask(std::string topic) : topic_(std::move(topic)) {}

    void setup(TaskContextBase &context) override { output_ = context.advertise<uint_t>(topic_); }
    void run(TaskContextBase &context) override { context.publish(output_, context.job()); }

  private:
    std::string topic_;
    Publisher<uint_t> output_;
};

// Keeps every number it reads and, with an output, passes each on
class CollectTask final : public TaskBase
{
  public:
    explicit CollectTask(std::string input, std::string output = {})
        : input_name_(std::move(input)), output_name_(std::move(output))
    {
    }

    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

    std::vector<uint_t> values;
    std::vector<real_t> origins;

  private:
    std::string input_name_;
    std::string output_name_;
    Subscription<uint_t> input_;
    Publisher<uint_t> output_;
};

void CollectTask::setup(TaskContextBase &context)
{
    input_ = context.subscribe<uint_t>(input_name_);
    if (!output_name_.empty())
    {
        output_ = context.advertise<uint_t>(output_name_);
    }
}

void CollectTask::run(TaskContextBase &context)
{
    for (const auto &message : context.take(input_))
    {
        values.push_back(*message.data);
        origins.push_back(message.origin);
        if (!output_name_.empty())
        {
            context.publish(output_, *message.data);
        }
    }
}

class StillPlant final : public PlantBase
{
  public:
    void step(real_t /*dt*/) override {}
};

ProcessConfig process(const std::string &name, Executor executor)
{
    ProcessConfig config;
    config.name = name;
    config.core = "core0";
    config.executor = executor;
    return config;
}

TaskConfig periodic(const std::string &name, real_t period, real_t execution = 0.0)
{
    TaskConfig config;
    config.name = name;
    config.process = "robot";
    config.period = period;
    config.execution = std::make_shared<ConstantExecutionTime>(execution);
    return config;
}

TaskConfig triggered(const std::string &name, const std::string &topic)
{
    TaskConfig config;
    config.name = name;
    config.process = "robot";
    config.triggers = {topic};
    return config;
}

// A runner with one core and one process, "robot"
std::unique_ptr<StackRunner> make_runner(Executor executor, const StackRunnerOptions &options = {})
{
    auto runner = std::make_unique<StackRunner>(options);
    runner->add_cores({"core0"}).add_process(process("robot", executor));
    return runner;
}

std::vector<TraceEvent> events_of(const StackReport &report, const std::string &task,
                                  TraceEventType type)
{
    std::vector<TraceEvent> events;
    std::copy_if(report.trace.begin(), report.trace.end(), std::back_inserter(events),
                 [&](const TraceEvent &event) { return event.task == task && event.type == type; });
    return events;
}

// The CPUs this program may run on, in order
std::vector<uint_t> allowed_cpus()
{
    cpu_set_t cpus;
    CPU_ZERO(&cpus);
    sched_getaffinity(0, sizeof(cpus), &cpus);
    std::vector<uint_t> allowed;
    for (uint_t i = 0; i < CPU_SETSIZE; ++i)
    {
        if (CPU_ISSET(i, &cpus))
        {
            allowed.push_back(i);
        }
    }
    return allowed;
}

CoreConfig core_on(const std::string &name, uint_t cpu)
{
    CoreConfig core;
    core.name = name;
    core.cpu = cpu;
    return core;
}

// How the operating system schedules the calling thread
struct Scheduled
{
    static Scheduled now();

    std::vector<uint_t> cpus;
    int policy{0};
    int priority{0};
    int nice{0};
    std::string name;
};

Scheduled Scheduled::now()
{
    Scheduled scheduled;
    scheduled.cpus = allowed_cpus();
    scheduled.policy = sched_getscheduler(0);
    sched_param parameters{};
    sched_getparam(0, &parameters);
    scheduled.priority = parameters.sched_priority;
    scheduled.nice = getpriority(PRIO_PROCESS, 0);
    std::array<char, 16> name{};
    pthread_getname_np(pthread_self(), name.data(), name.size());
    scheduled.name = name.data();
    return scheduled;
}

// Whether this user may give a thread the real-time priority
bool real_time_allowed(int_t priority)
{
    bool allowed = false;
    std::thread probe(
        [&]
        {
            sched_param parameters{};
            parameters.sched_priority = static_cast<int>(priority);
            allowed = sched_setscheduler(0, SCHED_FIFO, &parameters) == 0;
        });
    probe.join();
    return allowed;
}

// Run a stack of one task, whose process is as given, with its scheduling applied; how its thread
// was scheduled
Scheduled run_scheduled(const CoreConfig &core, const ProcessConfig &config, int_t priority = 0)
{
    Scheduled scheduled;
    StackRunnerOptions options;
    options.apply_scheduling = true;
    StackRunner runner(options);
    auto task = periodic("task_with_a_long_name", 0.01);
    task.priority = priority;
    runner.add_core(core).add_process(config).add_task(
        task, std::make_shared<CallTask>([&](TaskContextBase &) { scheduled = Scheduled::now(); }));
    runner.run(0.01);
    return scheduled;
}

const auto FIFO_PRIORITY = int_t{2};

} // namespace

// A period of 10 ms for 0.1 s: releases at 0, 10, ..., 100 ms, 11 of them, noted at the times they
// were due however late the thread woke
TEST(TestStackRunner, PeriodicReleases)
{
    auto runner = make_runner(Executor::THREAD_PER_TASK);
    runner->add_task(periodic("driver", 0.01));
    const auto report = runner->run(0.1);

    EXPECT_EQ(report.task("driver").n_released, 11u);
    EXPECT_GE(report.duration, 0.1);
    const auto releases = events_of(report, "driver", TraceEventType::RELEASE);
    ASSERT_EQ(releases.size(), 11u);
    for (uint_t k = 0; k < releases.size(); ++k)
    {
        EXPECT_NEAR(releases[k].time, 0.01 * static_cast<real_t>(k), TOLERANCE);
        EXPECT_EQ(releases[k].job, k);
    }
    EXPECT_TRUE(std::is_sorted(report.trace.begin(), report.trace.end(),
                               [](const TraceEvent &a, const TraceEvent &b)
                               { return a.time < b.time; }));
    // No job starts before it is released
    const auto &delays = report.task("driver").start_delays;
    EXPECT_TRUE(std::all_of(delays.begin(), delays.end(), [](real_t d) { return d >= 0.0; }));
}

// Messages reach the tasks they wake in order, with the origin of the first job's time, and a
// chain follows them
TEST(TestStackRunner, MessagesWakeTasks)
{
    auto runner = make_runner(Executor::THREAD_PER_TASK);
    runner->add_task(periodic("driver", 0.005), std::make_shared<CountTask>("/count"))
        .add_task(triggered("relay", "/count"), std::make_shared<CollectTask>("/count", "/relayed"))
        .add_task(triggered("reader", "/relayed"), std::make_shared<CollectTask>("/relayed"))
        .add_chain(ChainConfig{"through", {"/count", "/relayed"}});
    const auto report = runner->run(0.1);

    const auto relay = runner->task<CollectTask>("relay");
    const auto reader = runner->task<CollectTask>("reader");
    ASSERT_FALSE(reader->values.empty());
    for (uint_t k = 0; k < reader->values.size(); ++k)
    {
        EXPECT_EQ(reader->values[k], k);
        // A relay that woke late reads several messages in a job; what it publishes then has the
        // oldest origin of them
        EXPECT_LE(reader->origins[k], relay->origins[k]);
    }
    // The chain starts where the driver's job did, and ends at the reader's reads
    EXPECT_EQ(report.chain("through").n_ends, reader->values.size());
    const auto starts = events_of(report, "driver", TraceEventType::START);
    EXPECT_NEAR(relay->origins.front(), starts.front().time, TOLERANCE);
    EXPECT_GT(report.chain("through").latencies.front(), 0.0);
}

// SINGLE_THREADED runs every task on one thread, THREAD_PER_TASK each on its own; neither on the
// thread that called run()
TEST(TestStackRunner, ExecutorsAndThreads)
{
    const auto threads_of = [](Executor executor)
    {
        std::vector<std::thread::id> ids(2);
        auto runner = make_runner(executor);
        for (uint_t i = 0; i < ids.size(); ++i)
        {
            runner->add_task(periodic("task" + std::to_string(i), 0.01),
                             std::make_shared<CallTask>([&ids, i](TaskContextBase &)
                                                        { ids[i] = std::this_thread::get_id(); }));
        }
        runner->run(0.02);
        return ids;
    };
    const auto one = threads_of(Executor::SINGLE_THREADED);
    EXPECT_EQ(one[0], one[1]);
    EXPECT_NE(one[0], std::this_thread::get_id());
    const auto each = threads_of(Executor::THREAD_PER_TASK);
    EXPECT_NE(each[0], each[1]);
}

// A task without code takes the time its model gives, 2 ms, of the CPU; so its jobs' responses are
// at least that. One with code does so only when asked
TEST(TestStackRunner, EmulatesExecutionTimes)
{
    const auto run = [](bool emulate)
    {
        auto runner = make_runner(Executor::THREAD_PER_TASK, StackRunnerOptions{1, false, emulate});
        runner->add_task(periodic("no_code", 0.02, 0.002))
            .add_task(periodic("code", 0.02, 0.002),
                      std::make_shared<CallTask>([](TaskContextBase &) {}));
        return runner->run(0.05);
    };
    const auto least = [](const std::vector<real_t> &times)
    { return *std::min_element(times.begin(), times.end()); };

    const auto plain = run(false);
    ASSERT_FALSE(plain.task("no_code").execution_times.empty());
    EXPECT_GE(least(plain.task("no_code").execution_times), 0.002);
    EXPECT_GE(plain.task("no_code").min_response(), 0.002);
    EXPECT_LT(least(plain.task("code").execution_times), 0.002);
    EXPECT_TRUE(plain.trace.empty());

    const auto emulated = run(true);
    EXPECT_GE(least(emulated.task("code").execution_times), 0.002);
}

// 25 ms of work every 10 ms: the jobs pile up, all are released, and at most 4 fit in the 0.1 s
// with one more running at its end. Of the 11 released, those of 0 to 80 ms are late, their
// deadline of 10 ms passed before the end, and the one of 90 ms may be
TEST(TestStackRunner, Overload)
{
    auto runner = make_runner(Executor::THREAD_PER_TASK);
    runner->add_task(periodic("slow", 0.01, 0.025));
    const auto report = runner->run(0.1);
    const auto &stats = report.task("slow");
    EXPECT_EQ(stats.n_released, 11u);
    EXPECT_LE(stats.n_finished, 5u);
    EXPECT_GE(stats.n_finished, 1u);
    EXPECT_GE(stats.n_deadline_misses, 9u);
    EXPECT_LE(stats.n_deadline_misses, 10u);
}

// A queue of depth 1 keeps the newest message: the reader, on the driver's thread, runs only after
// the driver has published more than once, at its second job at the earliest
TEST(TestStackRunner, FullQueueDropsTheOldest)
{
    auto runner = make_runner(Executor::SINGLE_THREADED);
    auto reader = periodic("reader", 0.05);
    reader.offset = 0.045;
    TopicConfig topic;
    topic.name = "/count";
    topic.depth = 1;
    runner->add_topic(topic)
        .add_task(periodic("driver", 0.01), std::make_shared<CountTask>("/count"))
        .add_task(reader, std::make_shared<CollectTask>("/count"));
    const auto report = runner->run(0.06);
    // The jobs run in release order on the one thread, so at 45 ms jobs 0 to 4 have published
    EXPECT_EQ(runner->task<CollectTask>("reader")->values, std::vector<uint_t>{4});
    EXPECT_GE(report.topic("/count").n_dropped, 4u);
}

// The first job steps its process's clock 50 ms forward: the next release is the first period after
// that on the corrected clock, not that of 10 ms
TEST(TestStackRunner, CorrectedClockMovesReleases)
{
    std::vector<real_t> releases;
    auto runner = make_runner(Executor::THREAD_PER_TASK);
    runner->add_task(periodic("task", 0.01), std::make_shared<CallTask>(
                                                 [&releases](TaskContextBase &context)
                                                 {
                                                     releases.push_back(context.release_time());
                                                     if (context.job() == 0)
                                                     {
                                                         context.correct_clock({0.05, 0.0});
                                                     }
                                                 }));
    const auto report = runner->run(0.1);
    ASSERT_GE(releases.size(), 2u);
    EXPECT_NEAR(releases[0], 0.0, TOLERANCE);
    EXPECT_GE(releases[1], 0.05 - TOLERANCE);
    EXPECT_EQ(report.process("robot").clock.corrections().size(), 1u);
}

// What a task throws ends the run and comes out of run()
TEST(TestStackRunner, TaskThatThrows)
{
    auto runner = make_runner(Executor::THREAD_PER_TASK);
    runner->add_task(periodic("fine", 0.01))
        .add_task(periodic("broken", 0.01),
                  std::make_shared<CallTask>([](TaskContextBase &)
                                             { throw std::domain_error("broken"); }));
    EXPECT_THROW(runner->run(60.0), std::domain_error);
}

TEST(TestStackRunner, Stop)
{
    // From a task
    auto runner = make_runner(Executor::THREAD_PER_TASK);
    auto *stopped = runner.get();
    runner->add_task(periodic("task", 0.01), std::make_shared<CallTask>(
                                                 [stopped](TaskContextBase &context)
                                                 {
                                                     if (context.job() == 2)
                                                     {
                                                         stopped->stop();
                                                     }
                                                 }));
    const auto report = runner->run(60.0);
    EXPECT_GE(report.duration, 0.02);
    EXPECT_LT(report.duration, 30.0);
    EXPECT_EQ(report.task("task").n_finished, 3u);

    // Before the run
    auto early = make_runner(Executor::THREAD_PER_TASK);
    early->add_task(periodic("task", 0.01));
    early->stop();
    EXPECT_EQ(early->run(60.0).task("task").n_finished, 0u);
}

TEST(TestStackRunner, RunsOnce)
{
    auto runner = make_runner(Executor::THREAD_PER_TASK);
    EXPECT_THROW(runner->run(0.0), std::invalid_argument);
    runner->add_task(periodic("task", 0.01));
    runner->run(0.01);
    EXPECT_THROW(runner->run(0.01), std::logic_error);
    EXPECT_THROW(runner->add_task(periodic("late", 0.01)), std::logic_error);
}

// The stack file of a simulation runs for real; one that only a simulation can run does not
TEST(TestStackRunner, StackFile)
{
    auto stack = json::parse(R"({
        "cores": ["core0"],
        "plant_step": 0.005,
        "processes": [{"name": "robot", "core": "core0", "policy": "FIFO", "priority": 80,
                       "clock": {"offset": 5.0}}],
        "topics": [{"name": "/unused", "latency": {"same_core": 0.001}}],
        "tasks": [{"name": "driver", "process": "robot", "period": 0.01,
                   "execution": {"constant": 0.0005}}]
    })");
    const auto options = StackRunnerOptions{};
    const auto report = StackRunner::from_json(stack, StackContext{}, options)->run(0.03);
    EXPECT_EQ(report.task("driver").n_released, 4u);
    EXPECT_NEAR(report.process("robot").clock.at(1.0), 1.0, TOLERANCE);

    StackContext with_plant;
    with_plant.plant = std::make_shared<StillPlant>();
    EXPECT_THROW(StackRunner::from_json(stack, with_plant, options), std::invalid_argument);
    stack["ideal"] = true;
    EXPECT_THROW(StackRunner::from_json(stack, StackContext{}, options), std::invalid_argument);
}

// A simulation reports the execution times its models gave
TEST(TestStackRunner, SimulationReportsExecutionTimes)
{
    StackSimulation sim(StackSimulationOptions{});
    sim.add_cores({"core0"})
        .add_process(process("robot", Executor::THREAD_PER_TASK))
        .add_task(periodic("task", 0.01, 0.002));
    // Jobs of 0 and 10 ms finish at 2 and 12 ms
    const auto report = sim.run(0.015);
    EXPECT_EQ(report.task("task").execution_times, (std::vector<real_t>{0.002, 0.002}));
    EXPECT_DOUBLE_EQ(report.task("task").mean_execution(), 0.002);
}

// The thread runs on the last CPU this program may use, with its process's nice value, which anyone
// may raise, and is named after its task, cut to Linux's 15 characters
TEST(TestStackRunner, AppliesCpuAndNice)
{
    const auto cpu = allowed_cpus().back();
    auto config = process("robot", Executor::THREAD_PER_TASK);
    config.nice = 19;
    const auto scheduled = run_scheduled(core_on("core0", cpu), config);
    EXPECT_EQ(scheduled.cpus, std::vector<uint_t>{cpu});
    EXPECT_EQ(scheduled.policy, SCHED_OTHER);
    EXPECT_EQ(scheduled.nice, 19);
    EXPECT_EQ(scheduled.name, "task_with_a_lon");
    // This thread, which ran it, is as it was
    EXPECT_EQ(allowed_cpus().back(), cpu);
    EXPECT_NE(Scheduled::now().nice, 19);

    config.executor = Executor::SINGLE_THREADED;
    EXPECT_EQ(run_scheduled(core_on("core0", cpu), config).name, "robot");
}

TEST(TestStackRunner, AppliesRealTimePolicies)
{
    if (!real_time_allowed(FIFO_PRIORITY + 1))
    {
        GTEST_SKIP() << "this user may not use real-time priorities (ulimit -r)";
    }
    const auto core = core_on("core0", allowed_cpus().back());
    auto config = process("robot", Executor::THREAD_PER_TASK);
    config.policy = SchedulingPolicy::FIFO;
    config.priority = FIFO_PRIORITY;
    EXPECT_EQ(run_scheduled(core, config).policy, SCHED_FIFO);
    EXPECT_EQ(run_scheduled(core, config).priority, FIFO_PRIORITY);
    // The task's own priority
    EXPECT_EQ(run_scheduled(core, config, FIFO_PRIORITY + 1).priority, FIFO_PRIORITY + 1);
    config.policy = SchedulingPolicy::ROUND_ROBIN;
    EXPECT_EQ(run_scheduled(core, config).policy, SCHED_RR);
}

// Without the rights the run does not start, and says which limit it needs
TEST(TestStackRunner, SchedulingNotAllowed)
{
    if (real_time_allowed(FIFO_PRIORITY))
    {
        GTEST_SKIP() << "this user may use real-time priorities";
    }
    auto config = process("robot", Executor::THREAD_PER_TASK);
    config.policy = SchedulingPolicy::FIFO;
    config.priority = FIFO_PRIORITY;
    try
    {
        run_scheduled(core_on("core0", allowed_cpus().back()), config);
        FAIL() << "the run started";
    }
    catch (const std::runtime_error &error)
    {
        EXPECT_NE(std::string(error.what()).find("RLIMIT_RTPRIO"), std::string::npos);
        EXPECT_NE(std::string(error.what()).find("robot"), std::string::npos);
    }
}

// A core with a process needs a CPU of its own that exists; one without a process needs none
TEST(TestStackRunner, ChecksTheCpus)
{
    const auto cpus = allowed_cpus();
    const auto run = [](const std::vector<CoreConfig> &cores)
    {
        StackRunnerOptions options;
        options.apply_scheduling = true;
        StackRunner runner(options);
        for (const auto &core : cores)
        {
            runner.add_core(core);
        }
        runner.add_process(process("robot", Executor::THREAD_PER_TASK));
        if (cores.size() > 1)
        {
            auto second = process("second", Executor::THREAD_PER_TASK);
            second.core = "core1";
            runner.add_process(second);
        }
        runner.add_task(periodic("task", 0.01), std::make_shared<CountTask>("/count"));
        return runner.run(0.01);
    };
    CoreConfig no_cpu;
    no_cpu.name = "core0";
    EXPECT_THROW(run({no_cpu}), std::invalid_argument);
    EXPECT_THROW(run({core_on("core0", CPU_SETSIZE + 1)}), std::invalid_argument);
    EXPECT_THROW(run({core_on("core0", cpus[0]), core_on("core1", cpus[0])}),
                 std::invalid_argument);
    EXPECT_EQ(run({core_on("core0", cpus[0])}).task("task").n_released, 2u);
}
