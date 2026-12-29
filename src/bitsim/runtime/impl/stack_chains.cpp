#include "bitsim/runtime/impl/stack_chains.h"
#include "bitsim/extern/nlohmann/json/json.hpp"

#include <algorithm>
#include <tuple>

namespace bitsim
{
namespace runtime
{
namespace impl
{

Chain::Chain(const ChainConfig &config) : config(config)
{
    stats.name = config.name;
    stats.topics = config.topics;
}

void add_read_mark(std::vector<ChainMark> &marks, const ChainMark &mark)
{
    const auto found =
        std::find_if(marks.begin(), marks.end(),
                     [&](const ChainMark &other)
                     { return other.chain == mark.chain && other.position == mark.position; });
    if (found == marks.end())
    {
        marks.push_back(mark);
        return;
    }
    found->oldest = std::min(found->oldest, mark.oldest);
    found->newest = std::max(found->newest, mark.newest);
}

void enter(Chain &chain, Time origin)
{
    // Readings of one publisher come in order; those of several may not
    chain.waiting.insert(std::upper_bound(chain.waiting.begin(), chain.waiting.end(), origin),
                         origin);
    ++chain.stats.n_entered;
}

void reach_end(Chain &chain, const ChainMark &mark, Time now)
{
    ++chain.stats.n_ends;
    chain.stats.ages.push_back(to_seconds(now - mark.oldest));
    const auto acted_on = std::upper_bound(chain.waiting.begin(), chain.waiting.end(), mark.newest);
    for (auto reading = chain.waiting.begin(); reading != acted_on; ++reading)
    {
        chain.stats.latencies.push_back(to_seconds(now - *reading));
    }
    chain.waiting.erase(chain.waiting.begin(), acted_on);
}

ChainEvent ChainEvent::entry(uint_t chain, Time origin, Time now)
{
    return {chain, false, now, origin, origin};
}

ChainEvent ChainEvent::end(const ChainMark &mark, Time now)
{
    return {mark.chain, true, now, mark.oldest, mark.newest};
}

// A list: a run has many
nlohmann::json ChainEvent::to_json() const { return {chain, is_end, time, oldest, newest}; }

ChainEvent ChainEvent::from_json(const nlohmann::json &value)
{
    return {value.at(0).get<uint_t>(), value.at(1).get<bool>(), value.at(2).get<Time>(),
            value.at(3).get<Time>(), value.at(4).get<Time>()};
}

std::vector<ChainStats> chain_stats(const std::vector<ChainConfig> &chains,
                                    std::vector<ChainEvent> events)
{
    // As they happened; at the same time, a reading enters before an end is reached
    std::stable_sort(events.begin(), events.end(),
                     [](const ChainEvent &a, const ChainEvent &b)
                     { return std::tie(a.time, a.is_end) < std::tie(b.time, b.is_end); });
    std::vector<Chain> followed(chains.begin(), chains.end());
    for (const auto &event : events)
    {
        auto &chain = followed.at(event.chain);
        if (event.is_end)
        {
            reach_end(chain, ChainMark(event.chain, 0, event.oldest, event.newest), event.time);
        }
        else
        {
            enter(chain, event.newest);
        }
    }
    std::vector<ChainStats> stats;
    for (const auto &chain : followed)
    {
        stats.push_back(chain.stats);
    }
    return stats;
}

} // namespace impl
} // namespace runtime
} // namespace bitsim
