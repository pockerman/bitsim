#include "bitsim/runtime/stack_runner.h"
#include "bitsim/runtime/clock/clock.h"
#include "bitsim/runtime/impl/stack_model.h"
#include "bitsim/runtime/impl/thread_scheduling.h"
#include "bitsim/runtime/impl/thread_usage.h"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <exception>
#include <latch>
#include <mutex>
#include <optional>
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
using impl::Time;
using impl::to_time;
using Lock = std::unique_lock<std::mutex>;

void check_duration(real_t duration)
{
    if (to_time(duration) <= 0)
    {
        throw std::invalid_argument("StackRunner: a run needs a positive duration");
    }
}

} // namespace

// The stack, and the threads that run it. The mutex guards everything here and in the model from
// when the threads start; a job's code runs without it
struct StackRunner::Impl : public impl::StackModel
{
    explicit Impl(const StackRunnerOptions &options)
        : impl::StackModel(options.seed, options.trace), options(options)
    {
    }

    class Context;

    void check_not_run() const;
    void prepare_scheduling();
    std::string thread_name(uint_t thread) const;
    std::exception_ptr enter_thread(uint_t thread) const;
    void run_threads(Time duration);
    void work(uint_t thread);
    void run_jobs(uint_t thread, Lock &lock);
    void run_job(Job &job, Lock &lock);
    Time execute(Job &job, Time now, Lock &lock);
    void finish(Job &job, Time now);
    void publish(const Job &job, const PendingMessage &held);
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
    std::mutex mutex;
    // one for each thread, notified when it may have something to do
    std::deque<std::condition_variable> wakeups;
    RealTimeClock clock;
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
    if (started)
    {
        throw std::logic_error("StackRunner: a runner runs once");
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

// Start a thread for each of the stack's, and wait for them all to end
void StackRunner::Impl::run_threads(Time duration)
{
    // Each thread is the stack's, on its CPU with its policy, before the time is 0
    std::latch ready(static_cast<std::ptrdiff_t>(threads.size()));
    std::vector<std::exception_ptr> failures(threads.size());
    std::vector<std::thread> workers;
    const auto join = [&workers]
    { std::for_each(workers.begin(), workers.end(), [](std::thread &worker) { worker.join(); }); };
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
        ready.wait();
        const auto failed = std::find_if(failures.begin(), failures.end(),
                                         [](const auto &failure) { return failure != nullptr; });
        if (failed != failures.end())
        {
            error = *failed;
            stopped = true;
        }
        end = stopped ? 0 : duration;
        clock.restart();
        running = true;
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
    const auto message = StackModel::publish(job, held, published);
    for (const uint_t index : topic_at(publisher_at(held.publisher).topic).subscribers)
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

StackReport StackRunner::run(real_t duration)
{
    check_duration(duration);
    impl_->check_not_run();
    impl_->prepare_scheduling();
    impl_->start(0);
    impl_->run_threads(to_time(duration));
    if (impl_->error)
    {
        std::rethrow_exception(impl_->error);
    }
    return impl_->report_in_order();
}

void StackRunner::stop()
{
    const Lock lock(impl_->mutex);
    impl_->end_now(impl_->running ? impl_->time() : 0);
}

std::shared_ptr<TaskBase> StackRunner::task(const std::string &name) const
{
    return impl_->code(name);
}

} // namespace runtime
} // namespace bitsim
