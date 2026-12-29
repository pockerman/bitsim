// A StackReport as JSON, and back

#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/runtime/stack_report.h"

namespace bitsim
{
namespace runtime
{

namespace
{

using json = nlohmann::json;
using Seconds = std::vector<real_t>;

template <typename T> json write_all(const std::vector<T> &values)
{
    auto list = json::array();
    for (const auto &value : values)
    {
        list.push_back(value.to_json());
    }
    return list;
}

template <typename T> std::vector<T> read_all(const json &list)
{
    std::vector<T> values;
    for (const auto &value : list)
    {
        values.push_back(T::from_json(value));
    }
    return values;
}

} // namespace

// A list, without the names of its fields: a run has many
json TraceEvent::to_json() const
{
    return {time, to_string(type), task, job, process, core, topic};
}

TraceEvent TraceEvent::from_json(const json &value)
{
    return {value.at(0).get<real_t>(),      read_trace_event_type(value.at(1).get<std::string>()),
            value.at(2).get<std::string>(), value.at(3).get<uint_t>(),
            value.at(4).get<std::string>(), value.at(5).get<std::string>(),
            value.at(6).get<std::string>()};
}

json TaskStats::to_json() const
{
    return {{"name", name},
            {"process", process},
            {"core", core},
            {"n_released", n_released},
            {"n_finished", n_finished},
            {"n_deadline_misses", n_deadline_misses},
            {"response_times", response_times},
            {"execution_times", execution_times},
            {"start_delays", start_delays},
            {"cpu_time", cpu_time},
            {"input_ages", input_ages}};
}

TaskStats TaskStats::from_json(const json &value)
{
    TaskStats stats;
    stats.name = value.at("name").get<std::string>();
    stats.process = value.at("process").get<std::string>();
    stats.core = value.at("core").get<std::string>();
    stats.n_released = value.at("n_released").get<uint_t>();
    stats.n_finished = value.at("n_finished").get<uint_t>();
    stats.n_deadline_misses = value.at("n_deadline_misses").get<uint_t>();
    stats.response_times = value.at("response_times").get<Seconds>();
    stats.execution_times = value.at("execution_times").get<Seconds>();
    stats.start_delays = value.at("start_delays").get<Seconds>();
    stats.cpu_time = value.at("cpu_time").get<real_t>();
    stats.input_ages = value.at("input_ages").get<std::map<std::string, Seconds>>();
    return stats;
}

json TopicStats::to_json() const
{
    return {{"name", name},     {"n_published", n_published}, {"n_delivered", n_delivered},
            {"n_lost", n_lost}, {"n_dropped", n_dropped},     {"latencies", latencies},
            {"ages", ages}};
}

TopicStats TopicStats::from_json(const json &value)
{
    TopicStats stats;
    stats.name = value.at("name").get<std::string>();
    stats.n_published = value.at("n_published").get<uint_t>();
    stats.n_delivered = value.at("n_delivered").get<uint_t>();
    stats.n_lost = value.at("n_lost").get<uint_t>();
    stats.n_dropped = value.at("n_dropped").get<uint_t>();
    stats.latencies = value.at("latencies").get<Seconds>();
    stats.ages = value.at("ages").get<Seconds>();
    return stats;
}

json ChainStats::to_json() const
{
    return {{"name", name},     {"topics", topics},       {"n_entered", n_entered},
            {"n_ends", n_ends}, {"latencies", latencies}, {"ages", ages}};
}

ChainStats ChainStats::from_json(const json &value)
{
    ChainStats stats;
    stats.name = value.at("name").get<std::string>();
    stats.topics = value.at("topics").get<std::vector<std::string>>();
    stats.n_entered = value.at("n_entered").get<uint_t>();
    stats.n_ends = value.at("n_ends").get<uint_t>();
    stats.latencies = value.at("latencies").get<Seconds>();
    stats.ages = value.at("ages").get<Seconds>();
    return stats;
}

json CoreStats::to_json() const
{
    return {{"name", name}, {"busy_time", busy_time}, {"n_context_switches", n_context_switches}};
}

CoreStats CoreStats::from_json(const json &value)
{
    return {value.at("name").get<std::string>(), value.at("busy_time").get<real_t>(),
            value.at("n_context_switches").get<uint_t>()};
}

json ProcessStats::to_json() const
{
    return {{"name", name}, {"core", core}, {"clock", clock.to_json()}};
}

ProcessStats ProcessStats::from_json(const json &value)
{
    return {value.at("name").get<std::string>(), value.at("core").get<std::string>(),
            ProcessClock::from_json(value.at("clock"))};
}

json StackReport::to_json() const
{
    return {{"duration", duration},
            {"trace", write_all(trace)},
            {"tasks", write_all(tasks)},
            {"cores", write_all(cores)},
            {"topics", write_all(topics)},
            {"chains", write_all(chains)},
            {"processes", write_all(processes)}};
}

StackReport StackReport::from_json(const json &value)
{
    StackReport report;
    report.duration = value.at("duration").get<real_t>();
    report.trace = read_all<TraceEvent>(value.at("trace"));
    report.tasks = read_all<TaskStats>(value.at("tasks"));
    report.cores = read_all<CoreStats>(value.at("cores"));
    report.topics = read_all<TopicStats>(value.at("topics"));
    report.chains = read_all<ChainStats>(value.at("chains"));
    report.processes = read_all<ProcessStats>(value.at("processes"));
    return report;
}

} // namespace runtime
} // namespace bitsim
