#ifndef BITSIM_RUNTIME_IMPL_STACK_MODEL_H
#define BITSIM_RUNTIME_IMPL_STACK_MODEL_H

/**
 * \file
 * \brief A stack, apart from what runs it: its cores, processes, threads, tasks, topics and chains,
 * what the tasks' code sees of them, and the trace and statistics of a run.
 */

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/chain_config.h"
#include "bitsim/runtime/core_config.h"
#include "bitsim/runtime/execution_time_base.h"
#include "bitsim/runtime/impl/stack_chains.h"
#include "bitsim/runtime/impl/stack_messages.h"
#include "bitsim/runtime/impl/stack_scheduling.h"
#include "bitsim/runtime/impl/stack_time.h"
#include "bitsim/runtime/impl/stack_topics.h"
#include "bitsim/runtime/impl/topic_use.h"
#include "bitsim/runtime/process_config.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/runtime/task_config.h"
#include "bitsim/runtime/task_context_base.h"
#include "bitsim/runtime/topic_config.h"

#include <memory>
#include <optional>
#include <string>
#include <typeindex>
#include <vector>

namespace bitsim
{
namespace runtime
{
namespace impl
{

///
/// @brief A stack: what it is made of, and what happened to it in a run
///
/// @details What runs the stack decides when things happen, and tells the model: every method that
/// needs the time takes it. The model keeps the rules that do not depend on it: what may be added,
/// how a message is stamped, queued and dropped, how its origin and its chains' readings pass from
/// what a job reads to what it publishes, and what is counted.
///
/// It does not lock: what runs the stack on several threads does.
///
struct StackModel
{
    ///
    /// @param seed The seed of the execution times, the losses and the clocks' noise
    /// @param keep_trace Whether record() keeps the events
    /// @param only_process The one process whose threads and tasks it keeps, the others of the
    /// stack being elsewhere; empty for all of them
    ///
    StackModel(uint_t seed, bool keep_trace, std::string only_process = {});

    // Whether the threads and tasks of the process are kept
    bool keeps(const std::string &process) const;

    // Building the stack, before it starts. Each checks what it adds
    void check_not_started() const;
    void add_core(const CoreConfig &config);
    void add_cores(const std::vector<std::string> &names);
    void add_process(const ProcessConfig &config);
    void add_topic(const TopicConfig &config);
    void add_task(const TaskConfig &config, std::shared_ptr<TaskBase> code);
    void add_chain(const ChainConfig &config);

    // Count that a reading entered a chain, or that the chain reached an end
    void enter_chain(uint_t chain, Time origin, Time now);
    void end_chain(const ChainMark &mark, Time now);

    ///
    /// @brief Set up the tasks, at the true time now, and link the chains to the topics they use
    ///
    void start(Time now);

    // One subscription a task and topic; without a type for a trigger
    uint_t subscribe(uint_t task, const std::string &topic, std::optional<std::type_index> type);
    uint_t advertise(uint_t task, const std::string &topic, std::type_index type);

    ///
    /// @brief The first period of a periodic task whose release its process's clock has not passed
    /// at the true time t
    ///
    uint_t first_period(uint_t task, Time t) const;

    ///
    /// @brief The true time of the release of period k, when the process's clock reads
    /// offset + k period
    ///
    Time periodic_release(uint_t task, uint_t period) const;

    ///
    /// @brief The task's next job, released at the true time release, with its execution time drawn
    ///
    Job release_job(uint_t task, Time release);

    ///
    /// @brief Count a job as finished at the true time now
    ///
    void finish_job(const Job &job, Time now);

    ///
    /// @brief Publish what a job held, at the true time now; the message, to pass to deliver() for
    /// each of the topic's subscribers
    ///
    StoredMessage publish(const Job &job, const PendingMessage &held, Time now);

    ///
    /// @brief Queue a message that arrives at the true time now, dropping the oldest if the queue
    /// is full
    ///
    void deliver(const MessageInTransit &delivery, Time now);

    void record(Time now, TraceEventType type, const Task &task, uint_t job,
                const std::string &topic = {});

    ///
    /// @brief The trace and statistics from the start to the true time now
    ///
    StackReport report(Time now) const;

    ///
    /// @brief What its tasks publish and read, once it has started
    ///
    std::vector<TopicUse> topic_uses() const;

    ///
    /// @brief The code of a task, by name
    /// @throws std::out_of_range for a task the stack does not have
    ///
    std::shared_ptr<TaskBase> code(const std::string &name) const;

    // The elements by index. The indices are the model's own, valid by construction, and these run
    // for every event: they are checked in Debug builds only
    Core &core_at(uint_t index) { return element(cores, index); }
    const Core &core_at(uint_t index) const { return element(cores, index); }
    Process &process_at(uint_t index) { return element(processes, index); }
    const Process &process_at(uint_t index) const { return element(processes, index); }
    Thread &thread_at(uint_t index) { return element(threads, index); }
    const Thread &thread_at(uint_t index) const { return element(threads, index); }
    Task &task_at(uint_t index) { return element(tasks, index); }
    const Task &task_at(uint_t index) const { return element(tasks, index); }
    Topic &topic_at(uint_t index) { return element(topics, index); }
    const Topic &topic_at(uint_t index) const { return element(topics, index); }
    Chain &chain_at(uint_t index) { return element(chains, index); }
    TopicSubscriber &subscriber_at(uint_t index) { return element(subscribers, index); }
    TopicPublisher &publisher_at(uint_t index) { return element(publishers, index); }

    bool keep_trace;
    std::string only_process;
    ExecutionTimeBase::generator_type generator;
    std::vector<Core> cores;
    std::vector<Process> processes;
    std::vector<Thread> threads;
    std::vector<Task> tasks;
    std::vector<Topic> topics;
    std::vector<TopicSubscriber> subscribers;
    std::vector<TopicPublisher> publishers;
    std::vector<Chain> chains;
    std::vector<TraceEvent> trace;
    // of one process alone, for the program that started them all to count the chains from
    std::vector<ChainEvent> chain_events;
    bool started{false};

  private:
    void link_chain(uint_t chain);
    TopicUse use_of(uint_t task, uint_t topic, bool publishes) const;
    uint_t topic_named(const std::string &name);
    void set_type(Topic &topic, std::type_index type);
};

///
/// @brief What a task's code sees of a StackModel: its process's clock, its job, and its topics. In
/// setup() it may subscribe and advertise; in run() read, publish and correct its clock
///
class TaskContext : public TaskContextBase
{
  public:
    ///
    /// @brief For setup(), at the true time now
    ///
    TaskContext(StackModel &model, uint_t task, Time now);

    ///
    /// @brief For run(), of a job that starts at the true time now
    ///
    TaskContext(StackModel &model, Job &job, Time now);

    real_t now() const override { return now_; }
    uint_t job() const override { return job_ ? job_->number : 0; }
    real_t release_time() const override { return release_; }
    const std::string &task_name() const override { return model_.task_at(task_).config.name; }
    void correct_clock(const ClockCorrection &correction) override;

  protected:
    uint_t subscribe_(const std::string &topic, std::type_index type) override;
    uint_t advertise_(const std::string &topic, std::type_index type) override;
    std::vector<RawMessage> take_(uint_t subscription) override;
    std::optional<RawMessage> latest_(uint_t subscription) override;
    void publish_(uint_t publisher, std::shared_ptr<const void> data) override;

    ///
    /// @brief The true time of a read. In a simulation a job's code takes no time, so it is when
    /// the job started
    ///
    virtual Time read_time_() const { return start_; }

  private:
    void in_setup_(const std::string &what) const;
    void in_run_(const std::string &what) const;
    TopicSubscriber &own_subscriber_(uint_t subscription);
    RawMessage read_(uint_t subscription, const StoredMessage &message);

    StackModel &model_;
    uint_t task_;
    Job *job_;
    Time start_;
    real_t now_;
    real_t release_;
};

} // namespace impl
} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_IMPL_STACK_MODEL_H
