// A software stack described in a file.
//
// The hello world examples so far built their stacks in C++. Here the stack is in a JSON file, and
// the program only reads it, runs it for 10 s and prints the report, so the stack changes without
// compiling. Two files come with the example:
//
// - stack_template.json has every key a stack file takes, to copy and fill in;
// - robot_stack.json is the stack of a mobile robot: eight tasks in four processes on two cores.
//
// What JSON cannot hold is a task's code. A task names it with its "type", and the program
// registers the type: here "relay", which passes messages from one topic to another.
//
// Usage: hello_world_stack_file [<stack file> ...]
// With no file, it runs the two above.

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/stack_context.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_simulation.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/runtime/task_context_base.h"
#include "bitsim/runtime/task_registry.h"
#include "bitsim/runtime/topic_endpoints.h"
#include "bitsim/utils/io/json_file_reader.h"

#include <exception>
#include <filesystem>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace
{

using namespace bitsim;
using namespace bitsim::runtime;

constexpr real_t DURATION = 10.0; // [s]
constexpr uint_t SEED = 42;       // of the random execution times and losses

// Passes the newest message of a topic on to another. Without a topic to read it publishes a new
// message at every job, as a sensor's driver; without one to publish on it only reads, as a motor's
class RelayTask final : public TaskBase
{
  public:
    RelayTask(std::optional<std::string> input, std::optional<std::string> output);

    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

  private:
    std::optional<std::string> input_topic_;
    std::optional<std::string> output_topic_;
    Subscription<std::string> input_;
    Publisher<std::string> output_;
};

RelayTask::RelayTask(std::optional<std::string> input, std::optional<std::string> output)
    : input_topic_(std::move(input)), output_topic_(std::move(output))
{
}

void RelayTask::setup(TaskContextBase &context)
{
    if (input_topic_)
    {
        input_ = context.subscribe<std::string>(*input_topic_);
    }
    if (output_topic_)
    {
        output_ = context.advertise<std::string>(*output_topic_);
    }
}

void RelayTask::run(TaskContextBase &context)
{
    auto text = std::string("Hello world");
    if (input_topic_)
    {
        const auto message = context.latest(input_);
        if (!message)
        {
            return;
        }
        text = message->value();
    }
    if (output_topic_)
    {
        context.publish(output_, text);
    }
}

// Builds a relay from its entry in the stack file
std::shared_ptr<TaskBase> build_relay(const TaskRegistry::json &task, const StackContext &)
{
    return std::make_shared<RelayTask>(utils::io::get_optional<std::string>(task, "subscribes"),
                                       utils::io::get_optional<std::string>(task, "publishes"));
}

void run_stack(const std::filesystem::path &file)
{
    auto sim = StackSimulation::from_file(file, StackContext{}, StackSimulationOptions{SEED});
    std::cout << file.filename().string() << "\n\n" << sim.run(DURATION).summary() << "\n";
}

} // namespace

int main(int argc, char **argv)
{
    // The type's name, how to build it, and the keys of its own that a task of it may have
    TaskRegistry::register_type("relay", {build_relay, {"subscribes", "publishes"}});

    std::vector<std::filesystem::path> files(argv + 1, argv + argc);
    if (files.empty())
    {
        files = {"stack_template.json", "robot_stack.json"};
    }
    try
    {
        for (const auto &file : files)
        {
            run_stack(file);
        }
    }
    catch (const std::exception &error)
    {
        std::cerr << error.what() << "\n";
        return 1;
    }
    return 0;
}
