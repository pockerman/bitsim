#include "bitsim/runtime/impl/stack_model.h"
#include "bitsim/runtime/impl/stack_checks.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace bitsim
{
namespace runtime
{
namespace impl
{

StackModel::StackModel(uint_t seed, bool keep_trace, std::string only_process)
    : keep_trace(keep_trace), only_process(std::move(only_process)), generator(seed)
{
}

bool StackModel::keeps(const std::string &process) const
{
    return only_process.empty() || process == only_process;
}

void StackModel::check_not_started() const
{
    if (started)
    {
        throw std::logic_error("Stack: cores, processes, topics and tasks are added before it "
                               "starts");
    }
}

void StackModel::add_core(const CoreConfig &config)
{
    check_not_started();
    check_core(config, cores);
    cores.emplace_back(config);
}

void StackModel::add_cores(const std::vector<std::string> &names)
{
    check_not_started();
    check_cores(names, cores);
    for (const auto &name : names)
    {
        cores.emplace_back(CoreConfig{name});
    }
}

void StackModel::add_process(const ProcessConfig &config)
{
    check_not_started();
    const uint_t core = check_process(config, cores, processes);
    processes.emplace_back(config, core);
    if (config.executor == Executor::SINGLE_THREADED && keeps(config.name))
    {
        auto &process = processes.back();
        process.thread = threads.size();
        threads.emplace_back(process, processes.size() - 1, config.priority,
                             core_at(core).round_robin_slice);
    }
}

void StackModel::add_task(const TaskConfig &config, std::shared_ptr<TaskBase> code)
{
    check_not_started();
    const uint_t process_index = check_task(config, processes, tasks);
    if (!keeps(config.process))
    {
        return;
    }
    const auto &process = process_at(process_index);
    uint_t thread = 0;
    if (process.thread)
    {
        thread = *process.thread;
    }
    else
    {
        thread = threads.size();
        threads.emplace_back(process, process_index,
                             config.priority != 0 ? config.priority : process.config.priority,
                             core_at(process.core).round_robin_slice);
    }
    tasks.emplace_back(config, std::move(code), process_index, thread,
                       core_at(process.core).config.name);
    // A trigger is a subscription that releases a job; its type comes from the tasks that use it
    for (const auto &trigger : config.triggers)
    {
        subscriber_at(subscribe(tasks.size() - 1, trigger, std::nullopt)).trigger = true;
    }
}

void StackModel::add_topic(const TopicConfig &config)
{
    check_not_started();
    check_topic(config);
    if (const auto found = find_named(topics, config.name))
    {
        auto &topic = topic_at(*found);
        if (topic.configured)
        {
            throw std::invalid_argument("Stack: topic " + config.name + " is added twice");
        }
        // Used by a trigger already: set how it behaves
        Topic configured(config, true);
        configured.subscribers = topic.subscribers;
        topic = configured;
        return;
    }
    topics.emplace_back(config, true);
}

void StackModel::add_chain(const ChainConfig &config)
{
    check_not_started();
    check_chain(config, chains);
    chains.emplace_back(config);
}

void StackModel::start(Time now)
{
    started = true;
    for (uint_t i = 0; i < tasks.size(); ++i)
    {
        if (task_at(i).code)
        {
            TaskContext context(*this, i, now);
            task_at(i).code->setup(context);
        }
    }
    // Each chain's topics learn where they are on it, once the tasks have said what they use
    for (uint_t i = 0; i < chains.size(); ++i)
    {
        link_chain(i);
    }
}

// Of a chain through processes that are elsewhere, only the topics used here are known, and what
// starts them all has to check its links
void StackModel::link_chain(uint_t index)
{
    const auto &config = chain_at(index).config;
    if (only_process.empty())
    {
        check_chain_links(config);
    }
    for (uint_t k = 0; k < config.topics.size(); ++k)
    {
        if (const auto topic = find_named(topics, config.topics[k]))
        {
            topic_at(*topic).chains.emplace_back(index, k);
        }
    }
}

void StackModel::check_chain_links(const ChainConfig &config) const
{
    const auto fail = [&](const std::string &what)
    { throw std::invalid_argument("Stack: chain " + config.name + " " + what); };

    std::vector<uint_t> path;
    for (const auto &name : config.topics)
    {
        const auto topic = find_named(topics, name);
        if (!topic)
        {
            fail("has a topic no task uses: " + name);
        }
        path.push_back(*topic);
    }
    if (!has_publisher(path.front()))
    {
        fail("has no task that publishes its first topic, " + config.topics.front());
    }
    for (uint_t k = 0; k + 1 < path.size(); ++k)
    {
        if (!has_hop(path[k], path[k + 1]))
        {
            fail("has no task that reads " + config.topics[k] + " and publishes " +
                 config.topics[k + 1]);
        }
    }
    if (topic_at(path.back()).subscribers.empty())
    {
        fail("has no task that reads its last topic, " + config.topics.back());
    }
}

bool StackModel::has_publisher(uint_t topic) const
{
    return std::any_of(publishers.begin(), publishers.end(),
                       [&](const TopicPublisher &publisher) { return publisher.topic == topic; });
}

// Whether a task reads the topic from and publishes on the topic to
bool StackModel::has_hop(uint_t from, uint_t to) const
{
    const auto &readers = topic_at(from).subscribers;
    return std::any_of(
        publishers.begin(), publishers.end(),
        [&](const TopicPublisher &publisher)
        {
            return publisher.topic == to &&
                   std::any_of(readers.begin(), readers.end(),
                               [&](uint_t reader)
                               { return element(subscribers, reader).task == publisher.task; });
        });
}

uint_t StackModel::topic_named(const std::string &name)
{
    if (const auto found = find_named(topics, name))
    {
        return *found;
    }
    TopicConfig config;
    config.name = name;
    topics.emplace_back(config, false);
    return topics.size() - 1;
}

void StackModel::set_type(Topic &topic, std::type_index type)
{
    if (topic.type && *topic.type != type)
    {
        throw std::invalid_argument("Stack: topic " + topic.config.name +
                                    " is used with two types of message");
    }
    topic.type = type;
}

uint_t StackModel::subscribe(uint_t task, const std::string &name,
                             std::optional<std::type_index> type)
{
    const uint_t topic = topic_named(name);
    if (type)
    {
        set_type(topic_at(topic), *type);
    }
    // One subscription a task and topic: a trigger's, or the one the task made already
    for (const uint_t index : topic_at(topic).subscribers)
    {
        if (subscriber_at(index).task == task)
        {
            return index;
        }
    }
    subscribers.emplace_back(task, topic);
    topic_at(topic).subscribers.push_back(subscribers.size() - 1);
    return subscribers.size() - 1;
}

uint_t StackModel::advertise(uint_t task, const std::string &name, std::type_index type)
{
    const uint_t topic = topic_named(name);
    set_type(topic_at(topic), type);
    publishers.emplace_back(task, topic);
    return publishers.size() - 1;
}

uint_t StackModel::first_period(uint_t index, Time t) const
{
    const auto &task = task_at(index);
    const auto &clock = process_at(task.process).clock;
    const real_t first =
        std::ceil((clock.at(to_seconds(t)) - task.config.offset) / task.config.period);
    return static_cast<uint_t>(std::max(first, 0.0));
}

Time StackModel::periodic_release(uint_t index, uint_t period) const
{
    const auto &task = task_at(index);
    const auto &clock = process_at(task.process).clock;
    return to_time(
        clock.when(task.config.offset + static_cast<real_t>(period) * task.config.period));
}

// Jobs are numbered as they are released: 0, 1, 2, ...
Job StackModel::release_job(uint_t index, Time release)
{
    auto &task = task_at(index);
    const uint_t number = task.stats.n_released++;
    record(release, TraceEventType::RELEASE, task, number);
    return Job(index, number, release, to_time(task.config.execution->draw(generator)));
}

void StackModel::finish_job(const Job &job, Time now)
{
    auto &task = task_at(job.task);
    ++task.stats.n_finished;
    task.stats.response_times.push_back(to_seconds(now - job.release));
    task.stats.execution_times.push_back(to_seconds(job.execution));
    record(now, TraceEventType::FINISH, task, job.number);
}

StoredMessage StackModel::publish(const Job &job, const PendingMessage &held, Time now)
{
    auto &topic = topic_at(publisher_at(held.publisher).topic);
    StoredMessage message{held.data, held.stamp, held.origin, topic.stats.n_published++};
    message.chains = held.chains;
    for (const auto &mark : held.chains)
    {
        if (mark.position == 0)
        {
            enter(chain_at(mark.chain), mark.oldest);
        }
    }
    record(now, TraceEventType::PUBLISH, task_at(job.task), job.number, topic.config.name);
    return message;
}

void StackModel::deliver(const MessageInTransit &delivery, Time now)
{
    auto &subscription = subscriber_at(delivery.subscriber);
    auto &topic = topic_at(subscription.topic);
    const auto &task = task_at(subscription.task);
    if (subscription.queue.size() >= topic.config.depth)
    {
        ++topic.stats.n_dropped;
        record(now, TraceEventType::DROP, task, subscription.queue.front().sequence,
               topic.config.name);
        subscription.queue.pop_front();
    }
    subscription.queue.push_back(delivery.message);
    subscription.queue.back().received = process_at(task.process).clock.at(to_seconds(now));
    ++topic.stats.n_delivered;
    topic.stats.latencies.push_back(to_seconds(now - delivery.published));
    record(now, TraceEventType::DELIVER, task, delivery.message.sequence, topic.config.name);
}

void StackModel::record(Time now, TraceEventType type, const Task &task, uint_t job,
                        const std::string &topic)
{
    if (keep_trace)
    {
        trace.push_back({to_seconds(now), type, task.config.name, job, task.config.process,
                         core_at(thread_at(task.thread).core).config.name, topic});
    }
}

StackReport StackModel::report(Time now) const
{
    StackReport report;
    report.duration = to_seconds(now);
    report.trace = trace;
    for (const auto &task : tasks)
    {
        report.tasks.push_back(task.stats);
    }
    for (const auto &core : cores)
    {
        report.cores.push_back(core.stats);
    }
    for (const auto &topic : topics)
    {
        report.topics.push_back(topic.stats);
    }
    for (const auto &chain : chains)
    {
        report.chains.push_back(chain.stats);
    }
    for (const auto &process : processes)
    {
        report.processes.emplace_back(process.config.name, core_at(process.core).config.name,
                                      process.clock);
    }
    return report;
}

std::shared_ptr<TaskBase> StackModel::code(const std::string &name) const
{
    const auto index = find_named(tasks, name);
    if (!index)
    {
        throw std::out_of_range("Stack: no task " + name);
    }
    return task_at(*index).code;
}

TaskContext::TaskContext(StackModel &model, uint_t task, Time now)
    : model_(model), task_(task), job_(nullptr), start_(now),
      now_(model.process_at(model.task_at(task).process).clock.at(to_seconds(now))), release_(now_)
{
}

TaskContext::TaskContext(StackModel &model, Job &job, Time now)
    : model_(model), task_(job.task), job_(&job), start_(now),
      now_(model.process_at(model.task_at(job.task).process)
               .clock.read(to_seconds(now), model.generator)),
      release_(model.process_at(model.task_at(job.task).process).clock.at(to_seconds(job.release)))
{
}

uint_t TaskContext::subscribe_(const std::string &topic, std::type_index type)
{
    in_setup_("subscribe to " + topic);
    return model_.subscribe(task_, topic, type);
}

uint_t TaskContext::advertise_(const std::string &topic, std::type_index type)
{
    in_setup_("advertise " + topic);
    return model_.advertise(task_, topic, type);
}

auto TaskContext::take_(uint_t subscription) -> std::vector<RawMessage>
{
    auto &queue = own_subscriber_(subscription).queue;
    std::vector<RawMessage> messages;
    for (auto &message : queue)
    {
        messages.push_back(read_(subscription, message));
    }
    queue.clear();
    return messages;
}

auto TaskContext::latest_(uint_t subscription) -> std::optional<RawMessage>
{
    auto &queue = own_subscriber_(subscription).queue;
    if (queue.empty())
    {
        return std::nullopt;
    }
    while (queue.size() > 1)
    {
        queue.pop_front();
    }
    return read_(subscription, queue.back());
}

void TaskContext::publish_(uint_t publisher, std::shared_ptr<const void> data)
{
    in_run_("publish");
    if (publisher >= model_.publishers.size() || model_.publisher_at(publisher).task != task_)
    {
        throw std::invalid_argument("Stack: task " + task_name() +
                                    " publishes with a publisher that is not its own");
    }
    // The outputs come from the oldest input read so far; with none, from this job
    const Time origin = job_->read_origin ? *job_->read_origin : start_;
    auto &held = job_->held.emplace_back(publisher, std::move(data), now_, origin);

    // A chain starts with the message on its first topic; on the others the message carries the
    // readings of the messages the job read on the topic before
    for (const auto &link : model_.topic_at(model_.publisher_at(publisher).topic).chains)
    {
        if (link.position == 0)
        {
            held.chains.emplace_back(link.chain, 0, origin, origin);
            continue;
        }
        const auto &reads = job_->chain_reads;
        const auto before =
            std::find_if(reads.begin(), reads.end(),
                         [&](const ChainMark &mark) {
                             return mark.chain == link.chain && mark.position == link.position - 1;
                         });
        if (before != reads.end())
        {
            held.chains.emplace_back(link.chain, link.position, before->oldest, before->newest);
        }
    }
}

void TaskContext::correct_clock(const ClockCorrection &correction)
{
    in_run_("correct its clock");
    job_->corrections.push_back(correction);
}

void TaskContext::in_setup_(const std::string &what) const
{
    if (job_)
    {
        throw std::logic_error("Stack: task " + task_name() + " can " + what + " only in setup()");
    }
}

void TaskContext::in_run_(const std::string &what) const
{
    if (!job_)
    {
        throw std::logic_error("Stack: task " + task_name() + " can " + what + " only in run()");
    }
}

TopicSubscriber &TaskContext::own_subscriber_(uint_t subscription)
{
    in_run_("read messages");
    if (subscription >= model_.subscribers.size() ||
        model_.subscriber_at(subscription).task != task_)
    {
        throw std::invalid_argument("Stack: task " + task_name() +
                                    " reads a subscription that is not its own");
    }
    return model_.subscriber_at(subscription);
}

// A message read: its age is counted, and its origin passes to what the job publishes
auto TaskContext::read_(uint_t subscription, const StoredMessage &message) -> RawMessage
{
    const Time now = read_time_();
    auto &stats = model_.topic_at(model_.subscriber_at(subscription).topic).stats;
    const real_t age = to_seconds(now - message.origin);
    stats.ages.push_back(age);
    model_.task_at(task_).stats.input_ages[stats.name].push_back(age);
    job_->read_origin =
        job_->read_origin ? std::min(*job_->read_origin, message.origin) : message.origin;
    // On a chain's last topic the read is an end of the chain; on another, its readings pass on
    for (const auto &mark : message.chains)
    {
        auto &chain = model_.chain_at(mark.chain);
        if (mark.position + 1 == chain.config.topics.size())
        {
            reach_end(chain, mark, now);
        }
        else
        {
            add_read_mark(job_->chain_reads, mark);
        }
    }
    return {message.data, message.stamp, to_seconds(message.origin), message.sequence,
            message.received};
}

} // namespace impl
} // namespace runtime
} // namespace bitsim
