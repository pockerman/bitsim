// Tests of a StackRunner that runs one process of a stack, connected to another over a transport:
// Unix sockets, and MQTT where a broker answers, at BITSIM_TEST_BROKER or this computer's. The two
// runners run on threads of the test: a StackRunner does not know where the others are.

#include "bitsim/bitsim_types.h"
#include "bitsim/distributed/message_transport_registry.h"
#include "bitsim/runtime/message_registry.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_runner.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/runtime/task_registry.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <unistd.h>

namespace
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::distributed::InProcessBus;
using bitsim::distributed::LossyTransport;
using bitsim::distributed::Transport;
using bitsim::distributed::MessageTransportRegistry;
using bitsim::runtime::Executor;
using bitsim::runtime::MessageRegistry;
using bitsim::runtime::ProcessConfig;
using bitsim::runtime::Publisher;
using bitsim::runtime::StackContext;
using bitsim::runtime::StackReport;
using bitsim::runtime::StackRunner;
using bitsim::runtime::StackRunnerOptions;
using bitsim::runtime::Subscription;
using bitsim::runtime::TaskBase;
using bitsim::runtime::TaskConfig;
using bitsim::runtime::TaskContextBase;
using bitsim::runtime::TaskRegistry;
using json = nlohmann::json;

const auto TOLERANCE = 2.0e-9;
const auto DURATION = 0.2;
// Enough for two threads to set up their tasks on a busy computer
const auto AHEAD = std::chrono::milliseconds(200);

struct Unregistered
{
};

// Publishes the number of its job, times ten
class CountTask final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override { count_ = context.advertise<uint_t>("/count"); }
    void run(TaskContextBase &context) override { context.publish(count_, 10 * context.job()); }

  private:
    Publisher<uint_t> count_;
};

// Keeps the messages of a topic and, with an output, passes each on
class RelayTask final : public TaskBase
{
  public:
    explicit RelayTask(std::string input, std::string output = {})
        : input_name_(std::move(input)), output_name_(std::move(output))
    {
    }

    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

    std::vector<uint_t> values;
    std::vector<uint_t> numbers;
    std::vector<real_t> origins;

  private:
    std::string input_name_;
    std::string output_name_;
    Subscription<uint_t> input_;
    Publisher<uint_t> output_;
};

void RelayTask::setup(TaskContextBase &context)
{
    input_ = context.subscribe<uint_t>(input_name_);
    if (!output_name_.empty())
    {
        output_ = context.advertise<uint_t>(output_name_);
    }
}

void RelayTask::run(TaskContextBase &context)
{
    for (const auto &message : context.take(input_))
    {
        values.push_back(*message.data);
        numbers.push_back(message.sequence);
        origins.push_back(message.origin);
        if (!output_name_.empty())
        {
            context.publish(output_, *message.data);
        }
    }
}

// Publishes nothing, on a topic of the type T
template <typename T> class SilentTask final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override { output_ = context.advertise<T>("/count"); }
    void run(TaskContextBase &context) override { context.publish(output_, T{}); }

  private:
    Publisher<T> output_;
};

// The stack: /count from robot to control every 10 ms, and /echo back
struct Runners
{
    Runners();
    void connect(std::unique_ptr<Transport> to_robot, std::unique_ptr<Transport> to_control);
    void run();

    std::shared_ptr<RelayTask> relay{std::make_shared<RelayTask>("/count", "/echo")};
    std::shared_ptr<RelayTask> listener{std::make_shared<RelayTask>("/echo")};
    std::unique_ptr<StackRunner> robot;
    std::unique_ptr<StackRunner> control;
    StackReport robot_report;
    StackReport control_report;
};

TaskConfig task(const std::string &name, const std::string &process)
{
    TaskConfig config;
    config.name = name;
    config.process = process;
    return config;
}

std::unique_ptr<StackRunner> runner_of(const std::string &process)
{
    StackRunnerOptions options;
    options.process = process;
    auto runner = std::make_unique<StackRunner>(options);
    runner->add_core({"core0"});
    for (const auto *name : {"robot", "control"})
    {
        ProcessConfig config;
        config.name = name;
        config.core = "core0";
        config.executor = Executor::SINGLE_THREADED;
        runner->add_process(config);
    }
    return runner;
}

Runners::Runners() : robot(runner_of("robot")), control(runner_of("control"))
{
    for (auto *runner : {robot.get(), control.get()})
    {
        auto count = task("count", "robot");
        count.period = 0.01;
        auto relay_config = task("relay", "control");
        relay_config.triggers = {"/count"};
        auto listen = task("listen", "robot");
        listen.triggers = {"/echo"};
        runner->add_topic({"/count", 100}).add_topic({"/echo", 100});
        runner->add_task(count, std::make_shared<CountTask>());
        runner->add_task(relay_config, relay).add_task(listen, listener);
        runner->add_chain({"there_and_back", {"/count", "/echo"}});
    }
}

void Runners::connect(std::unique_ptr<Transport> to_robot, std::unique_ptr<Transport> to_control)
{
    robot->connect(std::move(to_robot), {"/count", "/echo"});
    control->connect(std::move(to_control), {"/count", "/echo"});
}

void Runners::run()
{
    const auto start = std::chrono::steady_clock::now() + AHEAD;
    auto other = std::async(std::launch::async, [&] { return control->run(DURATION, start); });
    robot_report = robot->run(DURATION, start);
    control_report = other.get();
}

std::string broker()
{
    const char *given = std::getenv("BITSIM_TEST_BROKER");
    return given != nullptr ? given : "tcp://localhost:1883";
}

// Why there is no broker to test with, or nothing: asked once, as connecting takes a second
const std::string &no_broker()
{
    static const std::string reason = []() -> std::string
    {
        try
        {
            MessageTransportRegistry::create({{"type", "mqtt"}, {"broker", broker()}}, "bitsim-test");
        }
        catch (const std::runtime_error &error)
        {
            return error.what();
        }
        return {};
    }();
    return reason;
}

class TestStackProcess : public ::testing::Test
{
  protected:
    static void SetUpTestSuite();
};

void TestStackProcess::SetUpTestSuite()
{
    MessageRegistry::register_type<uint_t>(
        "count", [](const uint_t &value) { return json(value); },
        [](const json &value) { return value.get<uint_t>(); });
}

class TestStackProcessOver : public TestStackProcess,
                             public ::testing::WithParamInterface<std::string>
{
  protected:
    void SetUp() override;
    std::unique_ptr<Transport> join() const { return MessageTransportRegistry::create(transport_, world_); }

    json transport_;
    std::string world_{"bitsim-test-stack-" + std::to_string(getpid())};
};

void TestStackProcessOver::SetUp()
{
    transport_["type"] = GetParam();
    if (GetParam() != "mqtt")
    {
        return;
    }
    transport_["broker"] = broker();
    if (!no_broker().empty())
    {
        GTEST_SKIP() << no_broker();
    }
}

} // namespace

// Every message but those still on their way at the end arrives, in order, with the time of the
// reading behind it
TEST_P(TestStackProcessOver, TopicsCrossProcesses)
{
    Runners stack;
    stack.connect(join(), join());
    stack.run();

    const auto &count = stack.robot_report.topic("/count");
    const auto &arrived = stack.control_report.topic("/count");
    EXPECT_EQ(stack.robot_report.task("count").n_released, 21u);
    ASSERT_GT(arrived.n_delivered, 0u);
    EXPECT_LE(arrived.n_delivered + arrived.n_lost, count.n_published);
    EXPECT_EQ(count.n_delivered, 0u);

    ASSERT_FALSE(stack.relay->values.empty());
    const auto &starts = stack.robot_report.task("count").start_delays;
    for (uint_t i = 0; i < stack.relay->values.size(); ++i)
    {
        const auto number = stack.relay->numbers[i];
        EXPECT_EQ(stack.relay->values[i], 10 * number);
        EXPECT_NEAR(stack.relay->origins[i], 0.01 * static_cast<real_t>(number) + starts[number],
                    TOLERANCE);
    }
    // They take some time, measured by the clock both share, and none a whole run
    for (const auto latency : arrived.latencies)
    {
        EXPECT_GT(latency, 0.0);
        EXPECT_LT(latency, DURATION);
    }
    // The echo has the origin of the count behind it
    ASSERT_FALSE(stack.listener->values.empty());
    for (uint_t i = 0; i < stack.listener->values.size(); ++i)
    {
        const auto job = stack.listener->values[i] / 10;
        EXPECT_LE(stack.listener->origins[i], 0.01 * static_cast<real_t>(job) + starts[job] + TOLERANCE);
    }
}

INSTANTIATE_TEST_SUITE_P(Types, TestStackProcessOver, ::testing::Values("unix_socket", "mqtt"),
                         [](const auto &info) { return info.param; });

// Each reports its own process, and leaves the chains to what sees both
TEST_F(TestStackProcess, ReportsItsOwnProcess)
{
    InProcessBus bus;
    Runners stack;
    stack.connect(bus.connect(), bus.connect());
    stack.run();
    ASSERT_EQ(stack.control_report.tasks.size(), 1u);
    EXPECT_EQ(stack.control_report.tasks[0].name, "relay");
    EXPECT_EQ(stack.robot_report.tasks.size(), 2u);
    ASSERT_EQ(stack.control_report.processes.size(), 1u);
    EXPECT_EQ(stack.control_report.processes[0].name, "control");
    EXPECT_TRUE(stack.control_report.chains.empty());
    EXPECT_THROW(stack.robot->task("relay"), std::out_of_range);
}

// Half the messages are lost: the gaps in their numbers say which, up to the last that arrived
TEST_F(TestStackProcess, CountsLostMessages)
{
    InProcessBus bus;
    LossyTransport::Config network;
    network.loss = 0.5;
    Runners stack;
    stack.connect(bus.connect(), std::make_unique<LossyTransport>(bus.connect(), network));
    stack.run();
    const auto &arrived = stack.control_report.topic("/count");
    ASSERT_FALSE(stack.relay->numbers.empty());
    EXPECT_GT(arrived.n_lost, 0u);
    uint_t last = 0;
    for (const auto &event : stack.control_report.trace)
    {
        if (event.type == bitsim::runtime::TraceEventType::DELIVER)
        {
            last = event.job;
        }
    }
    EXPECT_EQ(arrived.n_delivered + arrived.n_lost, last + 1);
}

// A type that cannot be written is an error before the run starts, naming the topic
TEST_F(TestStackProcess, ATypeNotRegistered)
{
    InProcessBus bus;
    const auto runner = runner_of("robot");
    auto silent = task("silent", "robot");
    silent.period = 0.01;
    runner->add_task(silent, std::make_shared<SilentTask<Unregistered>>());
    runner->connect(bus.connect(), {"/count"});
    try
    {
        runner->run(DURATION);
        FAIL() << "it ran";
    }
    catch (const std::invalid_argument &error)
    {
        EXPECT_NE(std::string(error.what()).find("/count"), std::string::npos);
    }
}

// The runner of the other type, which receives, ends with an error that names both types
TEST_F(TestStackProcess, TwoTypesOnATopic)
{
    MessageRegistry::register_type<real_t>(
        "number", [](const real_t &value) { return json(value); },
        [](const json &value) { return value.get<real_t>(); });
    InProcessBus bus;
    Runners stack;
    const auto robot = runner_of("robot");
    auto silent = task("silent", "robot");
    silent.period = 0.01;
    robot->add_task(silent, std::make_shared<SilentTask<real_t>>());
    robot->connect(bus.connect(), {"/count"});
    stack.control->connect(bus.connect(), {"/count"});
    const auto start = std::chrono::steady_clock::now() + AHEAD;
    auto other = std::async(std::launch::async, [&] { return robot->run(DURATION, start); });
    try
    {
        stack.control->run(DURATION, start);
        FAIL() << "it read another type";
    }
    catch (const std::invalid_argument &error)
    {
        EXPECT_NE(std::string(error.what()).find("number"), std::string::npos);
        EXPECT_NE(std::string(error.what()).find("count"), std::string::npos);
    }
    EXPECT_NO_THROW(other.get());
}

// Something else publishes to the stack's transport
TEST_F(TestStackProcess, BytesThatAreNoMessage)
{
    InProcessBus bus;
    Runners stack;
    const auto stranger = bus.connect();
    stack.control->connect(bus.connect(), {"/count"});
    stranger->publish("hello");
    EXPECT_THROW(stack.control->run(DURATION), std::invalid_argument);
}

TEST_F(TestStackProcess, ChecksItsUse)
{
    InProcessBus bus;
    StackRunner whole;
    EXPECT_THROW(whole.connect(bus.connect(), {}), std::logic_error);
    EXPECT_THROW(runner_of("robot")->connect(nullptr, {}), std::invalid_argument);
    EXPECT_THROW(runner_of("nobody")->run(DURATION), std::invalid_argument);
    // The start had passed
    EXPECT_THROW(runner_of("robot")->run(DURATION, std::chrono::steady_clock::now()),
                 std::runtime_error);
}

// The code of the other process's tasks is not built: what it needs is there, not here. Its entries
// are checked all the same
TEST_F(TestStackProcess, AStackFile)
{
    uint_t n_built = 0;
    TaskRegistry::register_type("test_count", {[&](const json &, const StackContext &)
                                               {
                                                   ++n_built;
                                                   return std::make_shared<CountTask>();
                                               },
                                               {}});
    auto stack = json::parse(R"({
      "cores": ["core0"],
      "transport": {"type": "unix_socket"},
      "processes": [{"name": "robot", "core": "core0"}, {"name": "control", "core": "core0"}],
      "tasks": [
        {"name": "count", "process": "robot", "type": "test_count", "period": 0.01},
        {"name": "relay", "process": "control", "type": "test_count", "period": 0.01}
      ]
    })");
    StackRunnerOptions options;
    options.process = "robot";
    const auto runner = StackRunner::from_json(stack, {}, options);
    EXPECT_EQ(n_built, 1u);
    EXPECT_EQ(runner->run(0.02).tasks.size(), 1u);
    stack["tasks"][1]["perod"] = 1.0;
    EXPECT_THROW(StackRunner::from_json(stack, {}, options), std::invalid_argument);
}
