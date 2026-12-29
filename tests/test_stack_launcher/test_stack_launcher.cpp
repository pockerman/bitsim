// Tests of StackLauncher: real processes, over Unix sockets, and over MQTT where a broker answers, at
// BITSIM_TEST_BROKER or this computer's. The launcher needs a program with one thread, so nothing
// here may start one that lasts.

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/chain_config.h"
#include "bitsim/runtime/impl/stack_chains.h"
#include "bitsim/runtime/message_registry.h"
#include "bitsim/runtime/stack_launcher.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_simulation.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/runtime/task_registry.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

namespace
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::runtime::ChainConfig;
using bitsim::runtime::MessageRegistry;
using bitsim::runtime::Publisher;
using bitsim::runtime::StackContext;
using bitsim::runtime::StackLauncher;
using bitsim::runtime::StackReport;
using bitsim::runtime::StackRunnerOptions;
using bitsim::runtime::StackSimulation;
using bitsim::runtime::Subscription;
using bitsim::runtime::TaskBase;
using bitsim::runtime::TaskContextBase;
using bitsim::runtime::TaskRegistry;
using bitsim::runtime::impl::ChainEvent;
using bitsim::runtime::impl::ChainMark;
using json = nlohmann::json;
namespace fs = std::filesystem;

const auto DURATION = 0.2;
const auto PERIOD = 0.01;
// The job at which a task does what it was made to do, well after the run has started
const uint_t BAD_JOB = 3;

// Passes what it reads on, or without an input counts its jobs. At BAD_JOB it does what it is given
template <typename T> class RelayTask final : public TaskBase
{
  public:
    RelayTask(std::string input, std::string output, std::function<void()> at_bad_job)
        : input_name_(std::move(input)), output_name_(std::move(output)),
          at_bad_job_(std::move(at_bad_job))
    {
    }

    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

  private:
    std::string input_name_;
    std::string output_name_;
    std::function<void()> at_bad_job_;
    Subscription<T> input_;
    Publisher<T> output_;
};

template <typename T> void RelayTask<T>::setup(TaskContextBase &context)
{
    if (!input_name_.empty())
    {
        input_ = context.subscribe<T>(input_name_);
    }
    if (!output_name_.empty())
    {
        output_ = context.advertise<T>(output_name_);
    }
}

template <typename T> void RelayTask<T>::run(TaskContextBase &context)
{
    if (at_bad_job_ && context.job() == BAD_JOB)
    {
        at_bad_job_();
    }
    if (input_name_.empty())
    {
        context.publish(output_, static_cast<T>(context.job()));
        return;
    }
    for (const auto &message : context.take(input_))
    {
        if (!output_name_.empty())
        {
            context.publish(output_, *message.data);
        }
    }
}

// A task type of RelayTask, which does something at BAD_JOB
template <typename T = uint_t>
void register_relay(const std::string &type, const std::function<void()> &at_bad_job = {})
{
    TaskRegistry::register_type(type, {[at_bad_job](const json &task, const StackContext &)
                                       {
                                           return std::make_shared<RelayTask<T>>(
                                               task.value("input", ""), task.value("output", ""),
                                               at_bad_job);
                                       },
                                       {"input", "output"}});
}

template <typename T> void register_number(const std::string &name)
{
    MessageRegistry::register_type<T>(
        name, [](const T &value) { return json(value); },
        [](const json &value) { return value.get<T>(); });
}

// /count goes from robot to control every 10 ms, and comes back as /echo. The tasks of the two
// processes take turns in the file
json two_processes()
{
    return json::parse(R"({
      "cores": ["core0", "core1"],
      "transport": {"type": "unix_socket"},
      "processes": [{"name": "robot", "core": "core0"}, {"name": "control", "core": "core1"}],
      "topics": [{"name": "/count", "depth": 100}, {"name": "/echo", "depth": 100}],
      "tasks": [
        {"name": "count", "process": "robot", "type": "relay", "output": "/count",
         "period": 0.01},
        {"name": "relay", "process": "control", "type": "relay", "input": "/count",
         "output": "/echo", "triggers": ["/count"]},
        {"name": "listen", "process": "robot", "type": "relay", "input": "/echo",
         "triggers": ["/echo"]}
      ],
      "chains": [{"name": "there_and_back", "topics": ["/count", "/echo"]}]
    })");
}

// The stack with the relay, in the process control, of another type
json with_relay(const std::string &type)
{
    auto stack = two_processes();
    stack["tasks"][1]["type"] = type;
    return stack;
}

// What the run threw, which must be an Error
template <typename Error> std::string error_of(const json &stack, real_t duration = DURATION)
{
    try
    {
        StackLauncher::from_json(stack).run(duration);
    }
    catch (const Error &error)
    {
        return error.what();
    }
    return "nothing was thrown";
}

bool contains(const std::string &text, const std::string &part)
{
    return text.find(part) != std::string::npos;
}

// Whether a process runs: one that ended may be listed until its parent has asked how, as Z
bool is_running(pid_t pid)
{
    std::ifstream stream("/proc/" + std::to_string(pid) + "/stat");
    std::string line;
    if (!std::getline(stream, line))
    {
        return false;
    }
    return line.at(line.rfind(')') + 2) != 'Z';
}

class TestStackLauncher : public ::testing::Test
{
  protected:
    static void SetUpTestSuite();
    void SetUp() override;
    void TearDown() override { fs::remove_all(directory_); }

    // Writes the number of each process to a file of its name
    StackLauncher::ContextMaker pid_writer() const;
    // The number it wrote; 0 if it has not
    pid_t pid_of(const std::string &process) const;

    fs::path directory_;
};

void TestStackLauncher::SetUpTestSuite()
{
    register_number<uint_t>("count");
    register_number<real_t>("number");
    register_relay("relay");
    register_relay<real_t>("relay_number");
}

void TestStackLauncher::SetUp()
{
    directory_ = fs::temp_directory_path() / ("test_stack_launcher-" + std::to_string(getpid()));
    fs::create_directories(directory_);
    // The sockets too: a launcher that is killed cannot remove them
    setenv("XDG_RUNTIME_DIR", directory_.c_str(), 1);
}

StackLauncher::ContextMaker TestStackLauncher::pid_writer() const
{
    return [directory = directory_](const std::string &process)
    {
        // Renamed when it is whole, for a reader in another process
        std::ofstream(directory / (process + ".new")) << getpid();
        fs::rename(directory / (process + ".new"), directory / process);
        return StackContext{};
    };
}

pid_t TestStackLauncher::pid_of(const std::string &process) const
{
    pid_t pid = 0;
    std::ifstream(directory_ / process) >> pid;
    return pid;
}

// 0.2 s / 0.01 s = 20 periods, and the release at the end: 21 jobs
void check_report(const StackReport &report)
{
    ASSERT_EQ(report.tasks.size(), 3u);
    EXPECT_EQ(report.tasks[0].name, "count");
    EXPECT_EQ(report.tasks[1].name, "relay");
    EXPECT_EQ(report.tasks[2].name, "listen");
    EXPECT_EQ(report.task("count").n_released, 21u);
    ASSERT_EQ(report.processes.size(), 2u);
    EXPECT_EQ(report.process("control").core, "core1");
    EXPECT_GE(report.duration, DURATION);

    // Each topic is counted where it is published and where it is read
    for (const auto *name : {"/count", "/echo"})
    {
        const auto &topic = report.topic(name);
        EXPECT_GT(topic.n_delivered, 0u);
        EXPECT_LE(topic.n_delivered + topic.n_lost, topic.n_published);
        ASSERT_EQ(topic.latencies.size(), topic.n_delivered);
        EXPECT_GT(topic.latency_percentile(0.5), 0.0);
        EXPECT_LT(topic.latency_percentile(0.5), DURATION);
    }

    // The chain crosses twice: a reading enters in robot, passes through control and ends in robot
    ASSERT_EQ(report.chains.size(), 1u);
    const auto &chain = report.chain("there_and_back");
    EXPECT_EQ(chain.n_entered, report.topic("/count").n_published);
    EXPECT_EQ(chain.n_ends, report.topic("/echo").ages.size());
    ASSERT_FALSE(chain.latencies.empty());
    EXPECT_LE(chain.latencies.size(), chain.n_entered);
    EXPECT_GT(*std::min_element(chain.latencies.begin(), chain.latencies.end()), 0.0);

    EXPECT_TRUE(std::is_sorted(report.trace.begin(), report.trace.end(),
                               [](const auto &a, const auto &b) { return a.time < b.time; }));
    EXPECT_GT(report.core("core0").busy_time, 0.0);
    EXPECT_GT(report.core("core1").busy_time, 0.0);
}

} // namespace

TEST_F(TestStackLauncher, RunsEachProcessAsOne)
{
    const auto launcher = StackLauncher::from_json(two_processes(), pid_writer());
    check_report(launcher.run(DURATION));
    const auto robot = pid_of("robot");
    const auto control = pid_of("control");
    EXPECT_NE(robot, control);
    EXPECT_NE(robot, getpid());
    EXPECT_NE(control, getpid());
    EXPECT_FALSE(is_running(robot));
    EXPECT_FALSE(is_running(control));

    // Again, in new processes
    check_report(launcher.run(DURATION));
    EXPECT_NE(pid_of("robot"), robot);
}

TEST_F(TestStackLauncher, OverMqtt)
{
    const char *given = std::getenv("BITSIM_TEST_BROKER");
    auto stack = two_processes();
    stack["transport"] = {{"type", "mqtt"},
                          {"broker", given != nullptr ? given : "tcp://localhost:1883"}};
    try
    {
        check_report(StackLauncher::from_json(stack).run(DURATION));
    }
    catch (const std::runtime_error &error)
    {
        // Its processes connect, not this program: asking here first would start threads
        const std::string what = error.what();
        if (contains(what, "no MQTT broker answers") || contains(what, "built without MQTT"))
        {
            GTEST_SKIP() << what;
        }
        throw;
    }
}

TEST_F(TestStackLauncher, AProcessThatCrashes)
{
    register_relay("killed", [] { raise(SIGKILL); });
    const auto what = error_of<std::runtime_error>(with_relay("killed"));
    EXPECT_TRUE(contains(what, "process control: was ended by signal 9")) << what;
    // The socket it left was removed
    EXPECT_TRUE(fs::is_empty(directory_ / "bitsim"));
}

TEST_F(TestStackLauncher, ATaskThatThrows)
{
    register_relay("throws", [] { throw std::domain_error("the filter diverged"); });
    const auto what = error_of<std::runtime_error>(with_relay("throws"));
    EXPECT_TRUE(contains(what, "process control: the filter diverged")) << what;
}

TEST_F(TestStackLauncher, AProcessThatExits)
{
    register_relay("exits", [] { _exit(0); });
    const auto what = error_of<std::runtime_error>(with_relay("exits"));
    EXPECT_TRUE(contains(what, "process control: ended before the run did")) << what;
}

// It is killed 5 s after the run was to end
TEST_F(TestStackLauncher, AProcessThatHangs)
{
    register_relay("hangs",
                   []
                   {
                       while (true)
                       {
                           pause();
                       }
                   });
    const auto what = error_of<std::runtime_error>(with_relay("hangs"));
    EXPECT_TRUE(contains(what, "process control: did not end")) << what;
}

// What one process alone cannot see
TEST_F(TestStackLauncher, ChecksTheWholeStack)
{
    const auto types = error_of<std::invalid_argument>(with_relay("relay_number"));
    EXPECT_TRUE(contains(types, "topic /echo is used with two types of message: count by task "
                                "listen, and number by task relay"))
        << types;

    auto stack = two_processes();
    stack["chains"][0]["topics"] = {"/echo", "/count"};
    const auto chain = error_of<std::invalid_argument>(stack);
    EXPECT_TRUE(contains(chain, "there_and_back has no task that reads /echo and publishes /count"))
        << chain;
}

// A task presses Ctrl-C at its fourth job: a run of a minute ends, with its report
TEST_F(TestStackLauncher, CtrlC)
{
    register_relay("interrupts", [] { kill(getppid(), SIGINT); });
    const auto report = StackLauncher::from_json(with_relay("interrupts")).run(60.0);
    EXPECT_GT(report.task("relay").n_finished, BAD_JOB);
    EXPECT_LT(report.duration, 30.0);
}

TEST_F(TestStackLauncher, AProgramWithThreads)
{
    std::promise<void> done;
    std::thread other([&] { done.get_future().wait(); });
    const auto what = error_of<std::logic_error>(two_processes());
    done.set_value();
    other.join();
    EXPECT_TRUE(contains(what, "other threads")) << what;
    // One that has ended is no reason
    EXPECT_NO_THROW(StackLauncher::from_json(two_processes()).run(0.02));
}

// A launcher killed in the middle of a run leaves no process behind
TEST_F(TestStackLauncher, EndsWithItsLauncher)
{
    const auto launcher = fork();
    if (launcher == 0)
    {
        StackLauncher::from_json(two_processes(), pid_writer()).run(60.0);
        _exit(0);
    }
    const auto wait_for = [](const std::function<bool()> &condition)
    {
        const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        while (!condition() && std::chrono::steady_clock::now() < until)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return condition();
    };
    ASSERT_TRUE(wait_for([&] { return pid_of("robot") > 0 && pid_of("control") > 0; }));
    kill(launcher, SIGKILL);
    waitpid(launcher, nullptr, 0);
    EXPECT_TRUE(wait_for(
        [&] { return !is_running(pid_of("robot")) && !is_running(pid_of("control")); }));
}

TEST_F(TestStackLauncher, ChecksItsUse)
{
    EXPECT_THROW(StackLauncher::from_json(two_processes()).run(0.0), std::invalid_argument);
    StackRunnerOptions one;
    one.process = "robot";
    EXPECT_THROW(StackLauncher::from_json(two_processes(), {}, one), std::invalid_argument);
    // An entry is checked before any process starts
    auto stack = two_processes();
    stack["tasks"][2]["perod"] = 1.0;
    EXPECT_THROW(StackLauncher::from_json(stack), std::invalid_argument);
    EXPECT_THROW(StackLauncher::from_file("no_such_stack.json"), std::runtime_error);
}

// Readings of 0, 10 and 20 ms, published 1 ms later in one process; ends at 15 ms, with the reading
// of 0, and at 40 ms, with that of 20, in another, whose events come first. The first end gives
// the reading of 0 a latency of 15 ms. The second gives that of 10, overtaken, 30, and that of 20,
// 20. The ages: 15 - 0 = 15 ms and 40 - 20 = 20 ms
TEST(TestChainEvents, CountsAChainAcrossProcesses)
{
    const auto ms = [](int64_t n) { return n * 1000000; };
    const std::vector<ChainEvent> events{
        ChainEvent::end(ChainMark(0, 1, ms(0), ms(0)), ms(15)),
        ChainEvent::end(ChainMark(0, 1, ms(20), ms(20)), ms(40)),
        ChainEvent::entry(0, ms(0), ms(1)),
        ChainEvent::entry(0, ms(10), ms(11)),
        ChainEvent::entry(0, ms(20), ms(21)),
    };
    const auto stats = bitsim::runtime::impl::chain_stats({ChainConfig{"c", {"/a", "/b"}}}, events);
    ASSERT_EQ(stats.size(), 1u);
    EXPECT_EQ(stats[0].n_entered, 3u);
    EXPECT_EQ(stats[0].n_ends, 2u);
    EXPECT_EQ(stats[0].latencies, (std::vector<real_t>{0.015, 0.030, 0.020}));
    EXPECT_EQ(stats[0].ages, (std::vector<real_t>{0.015, 0.020}));
}

// Everything in a report, exactly, by way of the bytes that go between processes
TEST(TestStackReport, GoesThroughMessagePack)
{
    register_number<uint_t>("count");
    register_relay("relay");
    auto stack = two_processes();
    stack["processes"][0]["clock"] = {{"offset", 0.002}, {"drift_ppm", 40.0}};
    const auto report = StackSimulation::from_json(stack, {}, {}).run(DURATION);
    const auto value = report.to_json();
    ASSERT_FALSE(report.trace.empty());
    const auto read = StackReport::from_json(json::from_msgpack(json::to_msgpack(value)));
    EXPECT_EQ(read.to_json(), value);
    EXPECT_EQ(read.summary(), report.summary());
    EXPECT_EQ(read.process("robot").clock.at(1.0), report.process("robot").clock.at(1.0));
}
