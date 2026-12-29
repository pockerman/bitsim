#include "bitsim/runtime/impl/merged_report.h"

#include <algorithm>

namespace bitsim
{
namespace runtime
{
namespace impl
{

namespace
{

template <typename T> void append(std::vector<T> &to, const std::vector<T> &from)
{
    to.insert(to.end(), from.begin(), from.end());
}

void add(CoreStats &to, const CoreStats &from)
{
    to.busy_time += from.busy_time;
    to.n_context_switches += from.n_context_switches;
}

void add(TopicStats &to, const TopicStats &from)
{
    to.n_published += from.n_published;
    to.n_delivered += from.n_delivered;
    to.n_lost += from.n_lost;
    to.n_dropped += from.n_dropped;
    append(to.latencies, from.latencies);
    append(to.ages, from.ages);
}

// Add each to the one of its name, if there is one
template <typename Stats> void add_by_name(std::vector<Stats> &to, const std::vector<Stats> &from)
{
    for (const auto &stats : from)
    {
        const auto found = std::find_if(
            to.begin(), to.end(), [&](const Stats &other) { return other.name == stats.name; });
        if (found == to.end())
        {
            to.push_back(stats);
        }
        else
        {
            add(*found, stats);
        }
    }
}

} // namespace

StackReport merged_report(const std::vector<StackReport> &reports,
                          const std::vector<std::string> &tasks)
{
    StackReport merged;
    for (const auto &report : reports)
    {
        merged.duration = std::max(merged.duration, report.duration);
        append(merged.trace, report.trace);
        append(merged.tasks, report.tasks);
        append(merged.processes, report.processes);
        add_by_name(merged.cores, report.cores);
        add_by_name(merged.topics, report.topics);
    }
    std::stable_sort(merged.trace.begin(), merged.trace.end(),
                     [](const TraceEvent &a, const TraceEvent &b) { return a.time < b.time; });
    const auto place = [&](const TaskStats &task)
    { return std::find(tasks.begin(), tasks.end(), task.name) - tasks.begin(); };
    std::stable_sort(merged.tasks.begin(), merged.tasks.end(),
                     [&](const TaskStats &a, const TaskStats &b) { return place(a) < place(b); });
    return merged;
}

} // namespace impl
} // namespace runtime
} // namespace bitsim
