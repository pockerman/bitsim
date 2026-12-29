#include "bitsim/runtime/stack_runner.h"
#include "bitsim/runtime/clock/clock.h"
#include "bitsim/runtime/impl/process_message.h"
#include "bitsim/runtime/impl/stack_model.h"
#include "bitsim/runtime/impl/thread_scheduling.h"
#include "bitsim/runtime/impl/thread_usage.h"
#include "bitsim/runtime/message_registry.h"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <exception>
#include <latch>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <thread>
#include <utility>

namespace bitsim
{
namespace runtime
{

namespace
{

using impl::Job;
using impl::MessageInTransit;
using impl::PendingMessage;
using impl::ProcessMessage;
using impl::Time;
using impl::to_time;
using Lock = std::unique_lock<std::mutex>;
using TimePoint = std::chrono::steady_clock::time_point;

// How long the receiver waits for a message before it looks whether the run has ended
constexpr auto RECEIVE_TIMEOUT = std::chrono::milliseconds(10);

void check_duration(real_t duration)
{
    if (to_time(duration) <= 0)
    {
        throw std::invalid_argument("StackRunner: a run needs a positive duration");
    }
}

// How a process of the stack reaches the others
struct ProcessConnection
{
    bool carries(const std::string &topic) const { return topics.count(topic) > 0; }

    std::unique_ptr<distributed::Transport> transport;
    std::set<std::string> topics;
    // the number the next message of a process on a topic should have, by both their names
    std::map<std::pair<std::string, std::string>, uint_t> expected;
};

} // namespace

// The stack, and the threads that run it. The mutex guards everything here and in the model from
// when the threads start; a job's code runs without it
struct StackRunner::Impl : public impl::StackModel
{
    explicit Impl(const StackRunnerOptions &options)
        : impl::StackModel(options.seed, options.trace, options.process), options(options)
    {
    }

    class Context;

    void check_not_run() const;
    void set_up();
    void check_process() const;
    void check_connected_topics() const;
    void prepare_scheduling();
    impl::ThreadScheduling receiver_scheduling() const;
    std::string thread_name(uint_t thread) const;
    std::exception_ptr enter_thread(uint_t thread) const;
    StackReport run(Time duration, std::optional<TimePoint> start);
    void run_threads(Time duration, std::optional<TimePoint> start);
    void start_time(Time duration, std::optional<TimePoint> start);
    void work(uint_t thread);
    void run_jobs(uint_t thread, Lock &lock);
    void run_job(Job &job, Lock &lock);
    Time execute(Job &job, Time now, Lock &lock);
    void finish(Job &job, Time now);
    void publish(const Job &job, const PendingMessage &held);
    void hand_over(uint_t topic, const impl::StoredMessage &message, Time published);
    void receive();
    void receive_messages();
    void take_in(const std::string &bytes);
    void check_marks(const ProcessMessage &message) const;
    uint_t count_lost(const ProcessMessage &message);
    void push_job(uint_t task, Time release);
    void push_due_jobs(uint_t thread, Time now);
    Time next_wakeup(uint_t thread) const;
    void set_next_release(uint_t task, uint_t period, Time now);
    void correct_clock(uint_t process, const ClockCorrection &correction, Time now);
    void check_deadline(const Job &job, Time now);
    void end_now(Time now);
    void fail(std::exception_ptr error);
    StackReport report_in_order() const;
    Time time() const { return to_time(clock.now()); }

    StackRunnerOptions options;
    // how each thread is to be scheduled; empty if the scheduling is not applied
    std::vector<impl::ThreadScheduling> schedulings;
    ProcessConnection connection;
    std::mutex mutex;
    // one for each thread, notified when it may have something to do
    std::deque<std::condition_variable> wakeups;
    RealTimeClock clock;
    bool ran{false};
    bool running{false};
    bool stopped{false};
    // when the run ends, and when its last job finished
    Time end{0};
    Time last_finish{0};
    // the first exception a task threw
    std::exception_ptr error;
};

// What a task's code sees, as in a simulation; but the queues are shared with other threads, and
// time passes while it runs
class StackRunner::Impl::Context final : public impl::TaskContext
{
  public:
    Context(Impl &runner, Job &job, Time now) : impl::TaskContext(runner, job, now), runner_(runner)
    {
    }

  protected:
    std::vector<RawMessage> take_(uint_t subscription) override;
    std::optional<RawMessage> latest_(uint_t subscription) override;
    Time read_time_() const override { return runner_.time(); }

  private:
    Impl &runner_;
};

auto StackRunner::Impl::Context::take_(uint_t subscription) -> std::vector<RawMessage>
{
    const Lock lock(runner_.mutex);
    return impl::TaskContext::take_(subscription);
}

auto StackRunner::Impl::Context::latest_(uint_t subscription) -> std::optional<RawMessage>
{
    const Lock lock(runner_.mutex);
    return impl::TaskContext::latest_(subscription);
}

void StackRunner::Impl::check_not_run() const
{
    if (ran)
    {
        throw std::logic_error("StackRunner: a runner runs once");
    }
}

void StackRunner::Impl::check_process() const
{
    if (!only_process.empty() && !impl::find_named(processes, only_process))
    {
        throw std::invalid_argument("StackRunner: the stack has no process " + only_process);
    }
}

// The topics that go to other processes, or come from them, need a type that can be written
void StackRunner::Impl::check_connected_topics() const
{
    for (const auto &topic : topics)
    {
        if (connection.carries(topic.config.name) && topic.type &&
            !MessageRegistry::is_registered(*topic.type))
        {
            throw std::invalid_argument("StackRunner: topic " + topic.config.name +
                                        " joins two processes, and its type of message, the C++ "
                                        "type " +
                                        topic.type->name() + ", is not in the MessageRegistry");
        }
    }
}

// Read how the threads are to be scheduled, and check that they can be, before anything runs
void StackRunner::Impl::prepare_scheduling()
{
    if (options.apply_scheduling)
    {
        schedulings = impl::read_scheduling(threads, processes, cores);
        impl::check_scheduling_allowed(schedulings);
    }
}

// As the thread of the process with the highest priority: a message taken in late delays its task
impl::ThreadScheduling StackRunner::Impl::receiver_scheduling() const
{
    return *std::max_element(schedulings.begin(), schedulings.end(),
                             [](const auto &a, const auto &b) { return a.priority < b.priority; });
}

// Its task, or the process whose tasks it all runs
std::string StackRunner::Impl::thread_name(uint_t index) const
{
    const auto &process = process_at(thread_at(index).process);
    if (process.thread)
    {
        return process.config.name;
    }
    const auto task = std::find_if(tasks.begin(), tasks.end(),
                                   [&](const impl::Task &task) { return task.thread == index; });
    return task->config.name;
}

// Make the calling thread the stack's; what went wrong, or none
std::exception_ptr StackRunner::Impl::enter_thread(uint_t index) const
{
    try
    {
        impl::name_thread(thread_name(index));
        if (!schedulings.empty())
        {
            impl::apply_scheduling(schedulings.at(index));
        }
    }
    catch (...)
    {
        return std::current_exception();
    }
    return nullptr;
}

// Set up the tasks, if the scheduling asked for is possible
void StackRunner::Impl::set_up()
{
    check_process();
    prepare_scheduling();
    start(0);
}

StackReport StackRunner::Impl::run(Time duration, std::optional<TimePoint> start_at)
{
    check_not_run();
    ran = true;
    if (!started)
    {
        set_up();
    }
    check_connected_topics();
    run_threads(duration, start_at);
    if (error)
    {
        std::rethrow_exception(error);
    }
    return report_in_order();
}

// Let the threads go: the time is 0 now, or at start
void StackRunner::Impl::start_time(Time duration, std::optional<TimePoint> start)
{
    const auto now = std::chrono::steady_clock::now();
    if (!error && start && *start < now)
    {
        error = std::make_exception_ptr(std::runtime_error(
            "StackRunner: the time the run was to start had passed when its tasks were ready"));
        stopped = true;
    }
    end = stopped ? 0 : duration;
    clock.restart(stopped ? now : start.value_or(now));
    running = true;
}

// Start a thread for each of the stack's, and wait for them all to end
void StackRunner::Impl::run_threads(Time duration, std::optional<TimePoint> start)
{
    // Each thread is the stack's, on its CPU with its policy, before the time is 0
    std::latch ready(static_cast<std::ptrdiff_t>(threads.size()));
    std::thread receiver;
    std::vector<std::exception_ptr> failures(threads.size());
    std::vector<std::thread> workers;
    const auto join = [&]
    {
        std::for_each(workers.begin(), workers.end(), [](std::thread &worker) { worker.join(); });
        if (receiver.joinable())
        {
            receiver.join();
        }
    };
    try
    {
        // The threads wait for the lock, so that none runs before the time is 0
        const Lock lock(mutex);
        for (uint_t i = 0; i < threads.size(); ++i)
        {
            wakeups.emplace_back();
        }
        workers.reserve(threads.size());
        for (uint_t i = 0; i < threads.size(); ++i)
        {
            workers.emplace_back(
                [this, i, &ready, &failures]
                {
                    failures[i] = enter_thread(i);
                    ready.count_down();
                    work(i);
                });
        }
        if (connection.transport)
        {
            receiver = std::thread([this] { receive(); });
        }
        ready.wait();
        const auto failed = std::find_if(failures.begin(), failures.end(),
                                         [](const auto &failure) { return failure != nullptr; });
        if (failed != failures.end())
        {
            error = *failed;
            stopped = true;
        }
        start_time(duration, start);
        for (uint_t i = 0; i < tasks.size(); ++i)
        {
            if (task_at(i).periodic)
            {
                set_next_release(i, first_period(i, 0), 0);
            }
        }
    }
    catch (...)
    {
        // The system gave no more threads: those there are end at time 0
        join();
        throw;
    }
    join();
}

// What a thread does, from its start to its end
void StackRunner::Impl::work(uint_t thread)
{
    Lock lock(mutex);
    try
    {
        run_jobs(thread, lock);
    }
    catch (...)
    {
        fail(std::current_exception());
    }
    core_at(thread_at(thread).core).stats.n_context_switches += impl::thread_context_switches();
}

void StackRunner::Impl::run_jobs(uint_t index, Lock &lock)
{
    auto &jobs = thread_at(index).jobs;
    while (true)
    {
        const Time now = time();
        push_due_jobs(index, now);
        if (now >= end)
        {
            break;
        }
        if (jobs.empty())
        {
            wakeups[index].wait_for(lock, std::chrono::nanoseconds(next_wakeup(index) - now));
            continue;
        }
        Job job = std::move(jobs.front());
        jobs.pop_front();
        run_job(job, lock);
    }
    // The jobs still waiting are not started, but may be late already
    for (const auto &job : jobs)
    {
        check_deadline(job, end);
    }
}

void StackRunner::Impl::run_job(Job &job, Lock &lock)
{
    const Time start = time();
    auto &task = task_at(job.task);
    task.stats.start_delays.push_back(impl::to_seconds(start - job.release));
    record(start, TraceEventType::START, task, job.number);
    job.execution = execute(job, start, lock);
    finish(job, time());
}

// Run the job's code, without the lock; the time it had the CPU
Time StackRunner::Impl::execute(Job &job, Time now, Lock &lock)
{
    const auto &code = task_at(job.task).code;
    const Time emulated = !code || options.emulate_execution ? job.execution : 0;
    Context context(*this, job, now);
    lock.unlock();
    Time used = 0;
    try
    {
        const Time before = impl::thread_cpu_time();
        if (code)
        {
            code->run(context);
        }
        do
        {
            used = impl::thread_cpu_time() - before;
        } while (used < emulated);
    }
    catch (...)
    {
        lock.lock();
        throw;
    }
    lock.lock();
    return used;
}

void StackRunner::Impl::finish(Job &job, Time now)
{
    auto &task = task_at(job.task);
    const real_t execution = impl::to_seconds(job.execution);
    task.stats.cpu_time += execution;
    core_at(thread_at(task.thread).core).stats.busy_time += execution;
    finish_job(job, now);
    check_deadline(job, now);
    last_finish = std::max(last_finish, now);
    // What the job published leaves now, and its corrections of the clock take effect
    for (const auto &held : job.held)
    {
        publish(job, held);
    }
    for (const auto &correction : job.corrections)
    {
        correct_clock(task.process, correction, time());
    }
}

void StackRunner::Impl::publish(const Job &job, const PendingMessage &held)
{
    const Time published = time();
    const auto stored = StackModel::publish(job, held, published);
    const uint_t index = publisher_at(held.publisher).topic;
    const auto &topic = topic_at(index);
    hand_over(index, stored, published);
    // With the lock, so that the messages leave in the order of their numbers
    if (connection.carries(topic.config.name))
    {
        const ProcessMessage message(only_process, topic.config.name,
                                     MessageRegistry::name(*topic.type), stored, published);
        connection.transport->publish(impl::encode(message, *topic.type));
    }
}

// Give a message to the topic's subscribers here, and wake those it triggers
void StackRunner::Impl::hand_over(uint_t topic, const impl::StoredMessage &message, Time published)
{
    for (const uint_t index : topic_at(topic).subscribers)
    {
        const Time arrived = time();
        deliver(MessageInTransit{index, message, published}, arrived);
        const auto &subscription = subscriber_at(index);
        if (subscription.trigger && arrived <= end)
        {
            push_job(subscription.task, arrived);
            wakeups[task_at(subscription.task).thread].notify_one();
        }
    }
}

// What the receiver's thread does, from its start to the end of the run
void StackRunner::Impl::receive()
{
    try
    {
        impl::name_thread("rx_" + only_process);
        if (!schedulings.empty())
        {
            impl::apply_scheduling(receiver_scheduling());
        }
        receive_messages();
    }
    catch (...)
    {
        const Lock lock(mutex);
        fail(std::current_exception());
    }
}

void StackRunner::Impl::receive_messages()
{
    const auto ended = [this]
    {
        const Lock lock(mutex);
        return time() >= end;
    };
    while (!ended())
    {
        if (const auto bytes = connection.transport->receive(RECEIVE_TIMEOUT))
        {
            take_in(*bytes);
        }
    }
}

// Queue a message from another process, if a task here reads its topic. The topics and their
// subscribers do not change during a run, so its value is decoded without the lock
void StackRunner::Impl::take_in(const std::string &bytes)
{
    auto message = impl::decode(bytes);
    const auto index = impl::find_named(topics, message.topic);
    // A transport may give back what this process sent
    if (message.process == only_process || !index || !connection.carries(message.topic) ||
        topic_at(*index).subscribers.empty())
    {
        return;
    }
    check_marks(message);
    // Without a type only tasks without code read it: they are triggered, and see no value
    if (const auto type = topic_at(*index).type)
    {
        message.stored.data = impl::decode_value(message, *type);
    }
    const Lock lock(mutex);
    if (time() < end)
    {
        auto &topic = topic_at(*index);
        topic.stats.n_lost += count_lost(message) * topic.subscribers.size();
        hand_over(*index, message.stored, message.published);
    }
}

// The chains of its marks are numbered as in the stack: another stack may have fewer
void StackRunner::Impl::check_marks(const ProcessMessage &message) const
{
    for (const auto &mark : message.stored.chains)
    {
        if (mark.chain >= chains.size() || mark.position >= chains[mark.chain].config.topics.size())
        {
            throw std::invalid_argument("StackRunner: a message on topic " + message.topic +
                                        " from process " + message.process +
                                        " is of a chain this stack does not have");
        }
    }
}

// How many messages of its process on its topic are missing between it and the one before
uint_t StackRunner::Impl::count_lost(const ProcessMessage &message)
{
    auto &expected = connection.expected[{message.process, message.topic}];
    const uint_t number = message.stored.sequence;
    const uint_t n_lost = number > expected ? number - expected : 0;
    expected = std::max(expected, number + 1);
    return n_lost;
}

// Release a job to its thread, whose jobs wait in the order they were released: a periodic one may
// be found due after a triggered one that was released later
void StackRunner::Impl::push_job(uint_t task, Time release)
{
    auto &jobs = thread_at(task_at(task).thread).jobs;
    const auto later =
        std::upper_bound(jobs.begin(), jobs.end(), release,
                         [](Time time, const Job &job) { return time < job.release; });
    jobs.insert(later, release_job(task, release));
}

// Release the jobs of the thread's periodic tasks that came due, each at the time it was due
void StackRunner::Impl::push_due_jobs(uint_t thread, Time now)
{
    for (uint_t i = 0; i < tasks.size(); ++i)
    {
        const auto &task = task_at(i);
        while (task.periodic && task.thread == thread && task.next_release <= std::min(now, end))
        {
            push_job(i, task.next_release);
            set_next_release(i, task.next_period + 1, 0);
        }
    }
}

// When a thread without jobs has something to do: its next release, or the end of the run
Time StackRunner::Impl::next_wakeup(uint_t thread) const
{
    Time next = end;
    for (const auto &task : tasks)
    {
        if (task.periodic && task.thread == thread)
        {
            next = std::min(next, task.next_release);
        }
    }
    return next;
}

// The release of the period is next, but not before now
void StackRunner::Impl::set_next_release(uint_t index, uint_t period, Time now)
{
    auto &task = task_at(index);
    task.next_period = period;
    task.next_release = std::max(periodic_release(index, period), now);
}

// Correct a process's clock, and release its periodic tasks by the corrected clock
void StackRunner::Impl::correct_clock(uint_t process, const ClockCorrection &correction, Time now)
{
    // The releases that came due by the clock as it was
    for (uint_t i = 0; i < threads.size(); ++i)
    {
        if (thread_at(i).process == process)
        {
            push_due_jobs(i, now);
        }
    }
    process_at(process).clock.correct(impl::to_seconds(now), correction);
    for (uint_t i = 0; i < tasks.size(); ++i)
    {
        const auto &task = task_at(i);
        if (task.periodic && task.process == process)
        {
            set_next_release(i, std::max(task.next_period, first_period(i, now)), now);
            wakeups[task.thread].notify_one();
        }
    }
}

// Count the job as late if its deadline passed before now
void StackRunner::Impl::check_deadline(const Job &job, Time now)
{
    auto &task = task_at(job.task);
    const Time deadline = job.release + task.deadline;
    if (task.deadline > 0 && now > deadline)
    {
        ++task.stats.n_deadline_misses;
        record(deadline, TraceEventType::DEADLINE_MISS, task, job.number);
    }
}

void StackRunner::Impl::end_now(Time now)
{
    stopped = true;
    end = std::min(end, now);
    for (auto &wakeup : wakeups)
    {
        wakeup.notify_one();
    }
}

void StackRunner::Impl::fail(std::exception_ptr failure)
{
    if (!error)
    {
        error = std::move(failure);
    }
    end_now(time());
}

// The report, up to the end of the last job. A thread notes a release or a missed deadline when it
// gets to it, at the time it was due: the trace is put in the order things happened
StackReport StackRunner::Impl::report_in_order() const
{
    auto result = report(std::max(end, last_finish));
    std::stable_sort(result.trace.begin(), result.trace.end(),
                     [](const TraceEvent &a, const TraceEvent &b) { return a.time < b.time; });
    if (!only_process.empty())
    {
        result.chains.clear();
        std::erase_if(result.processes,
                      [this](const ProcessStats &process) { return process.name != only_process; });
    }
    return result;
}

StackRunner::StackRunner(const StackRunnerOptions &options) : impl_(std::make_unique<Impl>(options))
{
}

StackRunner::~StackRunner() = default;

StackRunner &StackRunner::add_core(const CoreConfig &config)
{
    impl_->add_core(config);
    return *this;
}

StackRunner &StackRunner::add_cores(const std::vector<std::string> &names)
{
    impl_->add_cores(names);
    return *this;
}

StackRunner &StackRunner::add_process(const ProcessConfig &config)
{
    impl_->add_process(config);
    // The computer's clock, not the one the configuration models
    impl_->processes.back().clock = ProcessClock(ClockConfig{});
    return *this;
}

StackRunner &StackRunner::add_topic(const TopicConfig &config)
{
    impl_->add_topic(config);
    return *this;
}

StackRunner &StackRunner::add_task(const TaskConfig &config, std::shared_ptr<TaskBase> code)
{
    impl_->add_task(config, std::move(code));
    return *this;
}

StackRunner &StackRunner::add_chain(const ChainConfig &config)
{
    impl_->add_chain(config);
    return *this;
}

StackRunner &StackRunner::connect(std::unique_ptr<distributed::Transport> transport,
                                  const std::vector<std::string> &topics)
{
    impl_->check_not_run();
    if (impl_->only_process.empty())
    {
        throw std::logic_error("StackRunner: one that runs all the processes connects to no other");
    }
    if (!transport)
    {
        throw std::invalid_argument("StackRunner: no transport to connect with");
    }
    impl_->connection.transport = std::move(transport);
    impl_->connection.topics = {topics.begin(), topics.end()};
    return *this;
}

StackReport StackRunner::run(real_t duration)
{
    check_duration(duration);
    return impl_->run(to_time(duration), std::nullopt);
}

StackReport StackRunner::run(real_t duration, std::chrono::steady_clock::time_point start)
{
    check_duration(duration);
    return impl_->run(to_time(duration), start);
}

void StackRunner::stop()
{
    const Lock lock(impl_->mutex);
    // Before the time is 0, the run ends as it starts
    impl_->end_now(impl_->running ? std::max(impl_->time(), Time{0}) : 0);
}

void StackRunner::set_up_() { impl_->set_up(); }

std::vector<impl::TopicUse> StackRunner::topic_uses_() const { return impl_->topic_uses(); }

const std::vector<impl::ChainEvent> &StackRunner::chain_events_() const
{
    return impl_->chain_events;
}

std::shared_ptr<TaskBase> StackRunner::task(const std::string &name) const
{
    return impl_->code(name);
}

} // namespace runtime
} // namespace bitsim
