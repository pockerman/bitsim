#include "bitsim/runtime/impl/stack_process.h"
#include "bitsim/distributed/message_transport_registry.h"
#include "bitsim/runtime/impl/stack_chains.h"
#include "bitsim/runtime/impl/topic_use.h"
#include "bitsim/runtime/stack_file.h"

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <thread>
#include <vector>

namespace bitsim
{
namespace runtime
{
namespace impl
{

namespace
{

using json = nlohmann::json;

template <typename T> json write_all(const std::vector<T> &values)
{
    auto list = json::array();
    for (const auto &value : values)
    {
        list.push_back(value.to_json());
    }
    return list;
}

// While it exists, a runner stops when the launcher says so
class StopListener : private boost::noncopyable
{
  public:
    StopListener(ProcessChannel &launcher, StackRunner &runner);
    ~StopListener();

  private:
    ProcessChannel &launcher_;
    std::thread thread_;
};

// All the launcher says during a run is to stop; a launcher that is gone means the same
StopListener::StopListener(ProcessChannel &launcher, StackRunner &runner)
    : launcher_(launcher), thread_(
                               [&launcher, &runner]
                               {
                                   launcher.receive();
                                   runner.stop();
                               })
{
}

StopListener::~StopListener()
{
    launcher_.stop_receiving();
    thread_.join();
}

} // namespace

StackProcess::StackProcess(ProcessChannel &launcher, const json &stack, std::string world,
                           const StackRunnerOptions &options)
    : launcher_(launcher), stack_(stack), world_(std::move(world)), options_(options)
{
}

int StackProcess::run(const StackLauncher::ContextMaker &make_context)
{
    std::string what = "threw something that is no std::exception";
    try
    {
        run_(make_context);
        return EXIT_SUCCESS;
    }
    catch (const std::exception &error)
    {
        what = error.what();
    }
    catch (...)
    {
    }
    launcher_.send({{"error", what}});
    return EXIT_FAILURE;
}

void StackProcess::run_(const StackLauncher::ContextMaker &make_context)
{
    // First, so that a stack without a broker does not touch the robot
    auto transport = distributed::MessageTransportRegistry::create(read_transport(stack_), world_);
    const auto context = make_context ? make_context(options_.process) : StackContext{};
    const auto runner = StackRunner::from_json(stack_, context, options_);
    runner->set_up_();
    launcher_.send({{said::READY, write_all(runner->topic_uses_())}});

    const auto order = launcher_.receive();
    if (!order || !order->contains(said::START))
    {
        return;
    }
    runner->connect(std::move(transport), order->at(said::TOPICS).get<std::vector<std::string>>());
    const auto report = run_from_(*runner, *order);
    launcher_.send({{said::REPORT, report.to_json()},
                    {said::CHAIN_EVENTS, write_all(runner->chain_events_())}});
}

// The time 0 is of the steady clock, which the processes of a computer share
StackReport StackProcess::run_from_(StackRunner &runner, const json &order)
{
    const auto start = std::chrono::steady_clock::time_point(
        std::chrono::nanoseconds(order.at(said::START).get<std::int64_t>()));
    const StopListener listener(launcher_, runner);
    return runner.run(order.at(said::DURATION).get<real_t>(), start);
}

} // namespace impl
} // namespace runtime
} // namespace bitsim
