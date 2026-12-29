#ifndef BITSIM_EXAMPLES_STACK_IN_PROCESSES_TASKS_H
#define BITSIM_EXAMPLES_STACK_IN_PROCESSES_TASKS_H

// The task of stack_in_processes: it reads, computes for real, and publishes. What it computes, a
// product of two matrices, stands in for a filter's update or a planner's search: what matters is
// that nobody knows beforehand how long it takes on this computer. Told to, it crashes at one of
// its jobs, as a program with a bug does.

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/message_registry.h"
#include "bitsim/runtime/stack_context.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/runtime/task_context_base.h"
#include "bitsim/runtime/task_registry.h"
#include "bitsim/utils/io/json_file_reader.h"

#include <cstdlib>
#include <memory>
#include <optional>
#include <string>
#include <utility>

namespace stack_in_processes
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::runtime::MessageRegistry;
using bitsim::runtime::StackContext;
using bitsim::runtime::TaskBase;
using bitsim::runtime::TaskContextBase;
using bitsim::runtime::TaskRegistry;
using json = nlohmann::json;

// Reads the latest message on its input, multiplies matrices of size by size, and publishes on its
// output. A task without an input works at every job, one without an output publishes nothing. With
// a crash_job, its process ends there
class WorkTask final : public TaskBase
{
  public:
    WorkTask(std::optional<std::string> input, std::optional<std::string> output, uint_t size,
             std::optional<uint_t> crash_job);

    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

  private:
    std::optional<std::string> input_name_;
    std::optional<std::string> output_name_;
    bitsim::runtime::Subscription<real_t> input_;
    bitsim::runtime::Publisher<real_t> output_;
    bitsim::DynMat<real_t> factor_;
    bitsim::DynMat<real_t> product_;
    std::optional<uint_t> crash_job_;
};

inline WorkTask::WorkTask(std::optional<std::string> input, std::optional<std::string> output,
                          uint_t size, std::optional<uint_t> crash_job)
    : input_name_(std::move(input)), output_name_(std::move(output)),
      factor_(bitsim::DynMat<real_t>::Constant(static_cast<Eigen::Index>(size),
                                               static_cast<Eigen::Index>(size),
                                               1.0 / static_cast<real_t>(size))),
      product_(factor_), crash_job_(crash_job)
{
}

inline void WorkTask::setup(TaskContextBase &context)
{
    if (input_name_)
    {
        input_ = context.subscribe<real_t>(*input_name_);
    }
    if (output_name_)
    {
        output_ = context.advertise<real_t>(*output_name_);
    }
}

inline void WorkTask::run(TaskContextBase &context)
{
    if (crash_job_ && context.job() == *crash_job_)
    {
        std::abort();
    }
    if (input_name_ && !context.latest(input_))
    {
        return;
    }
    product_ = (factor_ * product_).eval();
    if (output_name_)
    {
        context.publish(output_, product_(0, 0));
    }
}

// The task type "work" of the stack file, with its keys "input" and "output", both optional, and
// "size", and "crash_job" for one that is to crash
inline void register_work_type()
{
    using bitsim::utils::io::get_optional;
    TaskRegistry::register_type("work",
                                {[](const json &task, const StackContext &)
                                 {
                                     return std::make_shared<WorkTask>(
                                         get_optional<std::string>(task, "input"),
                                         get_optional<std::string>(task, "output"),
                                         bitsim::utils::io::get_positive<uint_t>(task, "size"),
                                         get_optional<uint_t>(task, "crash_job"));
                                 },
                                 {"input", "output", "size", "crash_job"}});
}

// The type of the messages, which go from one process to another
inline void register_message_type()
{
    MessageRegistry::register_type<real_t>(
        "number", [](const real_t &value) { return json(value); },
        [](const json &value) { return value.get<real_t>(); });
}

} // namespace stack_in_processes
#endif // BITSIM_EXAMPLES_STACK_IN_PROCESSES_TASKS_H
