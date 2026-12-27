#include "bitsim/runtime/stack_simulation.h"
#include "bitsim/runtime/clock/process_clock.h"
#include "bitsim/runtime/impl/stack_checks.h"
#include "bitsim/runtime/impl/stack_events.h"
#include "bitsim/runtime/impl/stack_messages.h"
#include "bitsim/runtime/impl/stack_model.h"
#include "bitsim/runtime/impl/stack_scheduling.h"
#include "bitsim/runtime/impl/stack_time.h"
#include "bitsim/runtime/impl/stack_topics.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cstdint>
#include <map>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace bitsim
{
namespace runtime
{

namespace
{

using impl::check_no_plant;
using impl::check_plant;
using impl::Core;
using impl::Event;
using impl::EventKind;
using impl::EventQueue;
using impl::is_real_time;
using impl::Job;
using impl::MessageInTransit;
using impl::N_EVENT_KINDS;
using impl::NICE_0_WEIGHT;
using impl::PendingMessage;
using impl::Task;
using impl::Thread;
using impl::Time;
using impl::to_seconds;
using impl::to_time;
using impl::Topic;

} // namespace

// The stack, and the events that run it in simulated time
struct StackSimulation::Impl : public impl::StackModel
{
    explicit Impl(const StackSimulationOptions &options)
        : impl::StackModel(options.seed, options.trace)
    {
    }

    void push_first_releases();
    void handle(const Event &event);
    void release(const Event &event);
    void release_job(uint_t task);
    void push_periodic_release(uint_t task, uint_t period);
    Time next_release(uint_t task, uint_t period) const;
    void correct_clock(uint_t process, const ClockCorrection &correction);
    void move_releases(uint_t process);
    void check_deadline(const Event &event);
    void finish(const Event &event);
    void publish(const Job &job, const PendingMessage &held);
    void deliver(const Event &event);
    Time latency(const Topic &topic, uint_t from, uint_t to) const;
    void end_slice(const Event &event);
    void wake(uint_t thread);
    void make_ready(uint_t thread, bool preempted);
    bool should_preempt(Core &core) const;
    void dispatch(uint_t core);
    Time normal_slice(const Core &core, const Thread &thread) const;
    void run_on(uint_t core, uint_t thread);
    void count_time(Core &core);
    void advance_plant(Time t);
    void record(TraceEventType type, const Task &task, uint_t job);

    // The handlers of the events, in the order of EventKind
    static constexpr std::array<void (Impl::*)(const Event &), N_EVENT_KINDS> HANDLERS{
        &Impl::finish, &Impl::end_slice, &Impl::deliver, &Impl::check_deadline, &Impl::release};

    // the messages on their way, by number
    std::map<uint_t, MessageInTransit> in_transit;
    uint_t n_in_transit{0};
    EventQueue events;
    Time now{0};
    // the robot, stepped in steps of plant_step; plant_time is how far it has been advanced
    std::shared_ptr<PlantBase> plant;
    Time plant_step{0};
    Time plant_time{0};
};

void StackSimulation::Impl::record(TraceEventType type, const Task &task, uint_t job)
{
    StackModel::record(now, type, task, job);
}

// The first release of each periodic task that its process's clock reaches at or after now
void StackSimulation::Impl::push_first_releases()
{
    for (uint_t i = 0; i < tasks.size(); ++i)
    {
        if (task_at(i).periodic)
        {
            push_periodic_release(i, first_period(i, now));
        }
    }
}

// The release of period k, or now if the process's clock has passed it
Time StackSimulation::Impl::next_release(uint_t index, uint_t k) const
{
    return std::max<Time>(periodic_release(index, k), now);
}

void StackSimulation::Impl::push_periodic_release(uint_t index, uint_t k)
{
    auto &task = task_at(index);
    task.next_period = k;
    task.next_release = next_release(index, k);
    events.push(task.next_release, EventKind::RELEASE, index, k);
}

// Correct a process's clock now, and release its periodic tasks by the corrected clock
void StackSimulation::Impl::correct_clock(uint_t process, const ClockCorrection &correction)
{
    process_at(process).clock.correct(to_seconds(now), correction);
    move_releases(process);
}

// The next release of each periodic task of the process, by the process's clock as it is now: the
// first period the clock has not passed, and none the task was released for already
void StackSimulation::Impl::move_releases(uint_t process)
{
    for (uint_t i = 0; i < tasks.size(); ++i)
    {
        const auto &task = task_at(i);
        if (!task.periodic || task.process != process)
        {
            continue;
        }
        const auto period = std::max(task.next_period, first_period(i, now));
        if (period == task.next_period && next_release(i, period) == task.next_release)
        {
            continue; // the release did not move: the event queued for it stands
        }
        push_periodic_release(i, period);
    }
}

void StackSimulation::Impl::handle(const Event &event)
{
    (this->*HANDLERS[static_cast<uint_t>(event.kind)])(event);
}

void StackSimulation::Impl::release(const Event &event)
{
    const auto &task = task_at(event.index);
    if (event.value != task.next_period || event.time != task.next_release)
    {
        return; // a correction of the clock moved the release
    }
    release_job(event.index);
    push_periodic_release(event.index, event.value + 1);
}

void StackSimulation::Impl::release_job(uint_t index)
{
    const auto &task = task_at(index);
    auto &thread = thread_at(task.thread);
    const bool asleep = thread.jobs.empty();
    thread.jobs.push_back(StackModel::release_job(index, now));
    const uint_t job = thread.jobs.back().number;

    if (task.deadline > 0)
    {
        events.push(now + task.deadline, EventKind::DEADLINE, index, job);
    }
    if (asleep)
    {
        wake(task.thread);
    }
}

void StackSimulation::Impl::wake(uint_t index)
{
    auto &thread = thread_at(index);
    auto &core = core_at(thread.core);
    if (!is_real_time(thread.policy))
    {
        // A thread that slept is credited at most half a latency: it may run soon, but cannot
        // bank the time it slept
        thread.virtual_runtime =
            std::max(thread.virtual_runtime, core.min_virtual_runtime - core.latency / 2);
        if (core.running && !is_real_time(thread_at(*core.running).policy))
        {
            const Time granularity = core.wakeup_granularity * NICE_0_WEIGHT / thread.weight;
            core.wakeup_preemption =
                core.wakeup_preemption ||
                thread_at(*core.running).virtual_runtime - thread.virtual_runtime > granularity;
        }
    }
    make_ready(index, false);
}

void StackSimulation::Impl::make_ready(uint_t index, bool preempted)
{
    auto &thread = thread_at(index);
    auto &core = core_at(thread.core);
    if (!is_real_time(thread.policy))
    {
        core.normal_ready.insert({thread.virtual_runtime, index});
        return;
    }
    // A real-time thread preempted goes in front of the threads of its priority; one that wakes,
    // behind them
    auto &equals = core.ready[thread.priority];
    if (preempted)
    {
        equals.push_front(index);
    }
    else
    {
        equals.push_back(index);
    }
}

void StackSimulation::Impl::check_deadline(const Event &event)
{
    // A task's jobs finish in the order they were released
    auto &task = task_at(event.index);
    if (event.value >= task.stats.n_finished)
    {
        ++task.stats.n_deadline_misses;
        record(TraceEventType::DEADLINE_MISS, task, event.value);
    }
}

void StackSimulation::Impl::finish(const Event &event)
{
    auto &core = core_at(event.index);
    if (event.value != core.dispatch)
    {
        return; // the job was preempted before this time
    }
    const uint_t running = *core.running;
    auto &thread = thread_at(running);
    const auto job = thread.jobs.front();
    thread.jobs.pop_front();
    finish_job(job, now);
    // What the job published leaves now, and its corrections of the clock take effect
    for (const auto &held : job.held)
    {
        publish(job, held);
    }
    for (const auto &correction : job.corrections)
    {
        correct_clock(task_at(job.task).process, correction);
    }

    if (!thread.jobs.empty())
    {
        // The next job is already released: the thread goes on with it, in what is left of its
        // slice
        run_on(event.index, running);
        return;
    }
    // The thread sleeps until a job is released
    thread.slice_left = core.round_robin_slice;
    core.running.reset();
    ++core.dispatch;
}

void StackSimulation::Impl::publish(const Job &job, const PendingMessage &held)
{
    const auto message = StackModel::publish(job, held, now);
    auto &topic = topic_at(publisher_at(held.publisher).topic);
    const uint_t publisher_task = publisher_at(held.publisher).task;
    for (const uint_t index : topic.subscribers)
    {
        const auto &subscription = subscriber_at(index);
        if (topic.config.loss > 0.0 &&
            std::uniform_real_distribution<real_t>(0.0, 1.0)(generator) < topic.config.loss)
        {
            ++topic.stats.n_lost;
            StackModel::record(now, TraceEventType::LOSS, task_at(subscription.task),
                               message.sequence, topic.config.name);
            continue;
        }
        const uint_t number = n_in_transit++;
        in_transit.emplace(number, MessageInTransit{index, message, now});
        events.push(now + latency(topic, publisher_task, subscription.task), EventKind::DELIVER,
                    number, 0);
    }
}

// The time from one task to another, by where their processes are
Time StackSimulation::Impl::latency(const Topic &topic, uint_t from, uint_t to) const
{
    const auto &sender = task_at(from);
    const auto &receiver = task_at(to);
    if (sender.process == receiver.process)
    {
        return topic.same_process;
    }
    if (thread_at(sender.thread).core == thread_at(receiver.thread).core)
    {
        return topic.same_core;
    }
    return topic.other_core;
}

void StackSimulation::Impl::deliver(const Event &event)
{
    const auto found = in_transit.find(event.index);
    assert(found != in_transit.end());
    const MessageInTransit delivery = found->second;
    in_transit.erase(found);

    StackModel::deliver(delivery, now);

    const auto &subscription = subscriber_at(delivery.subscriber);
    if (subscription.trigger)
    {
        release_job(subscription.task);
    }
}

void StackSimulation::Impl::end_slice(const Event &event)
{
    auto &core = core_at(event.index);
    if (event.value != core.dispatch)
    {
        return; // the thread was preempted before this time
    }
    const uint_t running = *core.running;
    auto &thread = thread_at(running);
    const auto &job = thread.jobs.front();

    bool gives_way = false;
    if (is_real_time(thread.policy))
    {
        // ROUND_ROBIN: behind the threads of its priority, if there are any
        thread.slice_left = core.round_robin_slice;
        gives_way = !core.ready[thread.priority].empty();
    }
    else
    {
        // NORMAL: to a thread that has had less of its share
        gives_way =
            !core.normal_ready.empty() && core.normal_ready.begin()->first < thread.virtual_runtime;
        thread.slice_left = normal_slice(core, thread);
    }
    if (!gives_way)
    {
        run_on(event.index, running);
        return;
    }
    record(TraceEventType::PREEMPT, task_at(job.task), job.number);
    core.running.reset();
    ++core.dispatch;
    make_ready(running, false);
}

Time StackSimulation::Impl::normal_slice(const Core &core, const Thread &thread) const
{
    // The latency shared among the ready NORMAL threads by weight; with more threads than fit in
    // it at the minimum granularity, a longer period
    Time total_weight = thread.weight;
    for (const auto &[virtual_runtime, index] : core.normal_ready)
    {
        total_weight += thread_at(index).weight;
    }
    const auto n_threads = static_cast<Time>(core.normal_ready.size() + 1);
    const Time period = std::max(core.latency, n_threads * core.min_granularity);
    return std::max(core.min_granularity, period * thread.weight / total_weight);
}

bool StackSimulation::Impl::should_preempt(Core &core) const
{
    const auto &running = thread_at(*core.running);
    const bool wakeup_preemption = core.wakeup_preemption;
    core.wakeup_preemption = false;
    if (!core.ready.empty())
    {
        // A real-time thread is ready: it preempts a NORMAL thread, or one of lower priority
        return !is_real_time(running.policy) || core.ready.begin()->first > running.priority;
    }
    return !is_real_time(running.policy) && wakeup_preemption && !core.normal_ready.empty() &&
           core.normal_ready.begin()->first < running.virtual_runtime;
}

void StackSimulation::Impl::dispatch(uint_t index)
{
    auto &core = core_at(index);
    while (!core.ready.empty() && core.ready.begin()->second.empty())
    {
        core.ready.erase(core.ready.begin());
    }
    if (core.running)
    {
        if (!should_preempt(core))
        {
            return;
        }
        const uint_t running = *core.running;
        const auto &job = thread_at(running).jobs.front();
        record(TraceEventType::PREEMPT, task_at(job.task), job.number);
        core.running.reset();
        make_ready(running, true);
    }

    // Real-time threads first, then the NORMAL thread that has had least of its share
    uint_t next = 0;
    if (!core.ready.empty())
    {
        auto &queue = core.ready.begin()->second;
        next = queue.front();
        queue.pop_front();
    }
    else if (!core.normal_ready.empty())
    {
        next = core.normal_ready.begin()->second;
        core.normal_ready.erase(core.normal_ready.begin());
        thread_at(next).slice_left = normal_slice(core, thread_at(next));
    }
    else
    {
        return;
    }
    run_on(index, next);
}

void StackSimulation::Impl::run_on(uint_t index, uint_t thread_index)
{
    auto &core = core_at(index);
    auto &thread = thread_at(thread_index);
    auto &job = thread.jobs.front();
    auto &task = task_at(job.task);

    core.running = thread_index;
    core.segment_start = now;
    ++core.dispatch;
    if (core.last_ran != thread_index)
    {
        ++core.stats.n_context_switches;
        core.last_ran = thread_index;
    }

    if (!job.started)
    {
        job.started = true;
        task.stats.start_delays.push_back(to_seconds(now - job.release));
        record(TraceEventType::START, task, job.number);
        if (task.code)
        {
            impl::TaskContext context(*this, job, now);
            task.code->run(context);
        }
    }
    else
    {
        record(TraceEventType::RESUME, task, job.number);
    }

    events.push(now + job.remaining, EventKind::FINISH, index, core.dispatch);
    if (thread.policy != SchedulingPolicy::FIFO && thread.slice_left < job.remaining)
    {
        events.push(now + std::max<Time>(thread.slice_left, 0), EventKind::SLICE_END, index,
                    core.dispatch);
    }
}

void StackSimulation::Impl::count_time(Core &core)
{
    if (core.running)
    {
        auto &thread = thread_at(*core.running);
        const Time elapsed = now - core.segment_start;
        thread.jobs.front().remaining -= elapsed;
        thread.slice_left -= elapsed;
        if (!is_real_time(thread.policy))
        {
            thread.virtual_runtime += elapsed * NICE_0_WEIGHT / thread.weight;
        }
        task_at(thread.jobs.front().task).stats.cpu_time += to_seconds(elapsed);
        core.stats.busy_time += to_seconds(elapsed);
        core.segment_start = now;
    }

    // The least virtual runtime of the NORMAL threads, running or ready, which never goes back
    std::optional<Time> least;
    if (core.running && !is_real_time(thread_at(*core.running).policy))
    {
        least = thread_at(*core.running).virtual_runtime;
    }
    if (!core.normal_ready.empty())
    {
        const Time leftmost = core.normal_ready.begin()->first;
        least = least ? std::min(*least, leftmost) : leftmost;
    }
    if (least)
    {
        core.min_virtual_runtime = std::max(core.min_virtual_runtime, *least);
    }
}

// The plant, to the last step at or before t
void StackSimulation::Impl::advance_plant(Time t)
{
    if (!plant)
    {
        return;
    }
    while (plant_time + plant_step <= t)
    {
        plant->step(to_seconds(plant_step));
        plant_time += plant_step;
    }
}

StackSimulation::StackSimulation(const StackSimulationOptions &options)
    : impl_(std::make_unique<Impl>(options))
{
}

StackSimulation::~StackSimulation() = default;

StackSimulation::StackSimulation(StackSimulation &&) noexcept = default;

StackSimulation &StackSimulation::operator=(StackSimulation &&) noexcept = default;

StackSimulation &StackSimulation::add_core(const CoreConfig &config)
{
    impl_->add_core(config);
    return *this;
}

StackSimulation &StackSimulation::add_cores(const std::vector<std::string> &names)
{
    impl_->add_cores(names);
    return *this;
}

StackSimulation &StackSimulation::add_process(const ProcessConfig &config)
{
    impl_->add_process(config);
    return *this;
}

StackSimulation &StackSimulation::add_task(const TaskConfig &config, std::shared_ptr<TaskBase> code)
{
    impl_->add_task(config, std::move(code));
    return *this;
}

StackSimulation &StackSimulation::set_plant(std::shared_ptr<PlantBase> plant, real_t step)
{
    impl_->check_not_started();
    check_no_plant(impl_->plant != nullptr);
    check_plant(plant, step);
    impl_->plant = std::move(plant);
    impl_->plant_step = to_time(step);
    return *this;
}

StackSimulation &StackSimulation::add_topic(const TopicConfig &config)
{
    impl_->add_topic(config);
    return *this;
}

StackSimulation &StackSimulation::add_chain(const ChainConfig &config)
{
    impl_->add_chain(config);
    return *this;
}

void StackSimulation::run_until(real_t t)
{
    const Time end = to_time(t);
    if (end < impl_->now)
    {
        throw std::invalid_argument("StackSimulation: cannot run back in time");
    }
    if (!impl_->started)
    {
        impl_->start(impl_->now);
        impl_->push_first_releases();
    }

    auto &events = impl_->events;
    while (!events.empty() && events.next_time() <= end)
    {
        impl_->now = events.next_time();
        impl_->advance_plant(impl_->now);
        for (auto &core : impl_->cores)
        {
            impl_->count_time(core);
        }
        while (!events.empty() && events.next_time() == impl_->now)
        {
            impl_->handle(events.pop());
        }
        for (uint_t i = 0; i < impl_->cores.size(); ++i)
        {
            impl_->dispatch(i);
        }
    }

    impl_->now = end;
    impl_->advance_plant(end);
    for (auto &core : impl_->cores)
    {
        impl_->count_time(core);
    }
}

StackReport StackSimulation::run(real_t duration)
{
    run_until(now() + duration);
    return report();
}

real_t StackSimulation::now() const noexcept { return to_seconds(impl_->now); }

std::shared_ptr<TaskBase> StackSimulation::task(const std::string &name) const
{
    return impl_->code(name);
}

StackReport StackSimulation::report() const { return impl_->report(impl_->now); }

} // namespace runtime
} // namespace bitsim
