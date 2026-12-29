#include "bitsim/runtime/impl/topic_use.h"
#include "bitsim/extern/nlohmann/json/json.hpp"

#include <algorithm>
#include <map>
#include <set>
#include <stdexcept>
#include <utility>

namespace bitsim
{
namespace runtime
{
namespace impl
{

namespace
{

bool is_used(const std::vector<TopicUse> &uses, const std::string &topic, bool publishes)
{
    return std::any_of(uses.begin(), uses.end(),
                       [&](const TopicUse &use)
                       { return use.topic == topic && use.publishes == publishes; });
}

// Whether a task reads the topic from and publishes on the topic to
bool has_hop(const std::vector<TopicUse> &uses, const std::string &from, const std::string &to)
{
    return std::any_of(uses.begin(), uses.end(),
                       [&](const TopicUse &read)
                       {
                           return !read.publishes && read.topic == from &&
                                  std::any_of(uses.begin(), uses.end(),
                                              [&](const TopicUse &other) {
                                                  return other.publishes && other.topic == to &&
                                                         other.task == read.task;
                                              });
                       });
}

} // namespace

TopicUse::TopicUse(std::string process, std::string task, std::string topic, bool publishes,
                   std::string type)
    : process(std::move(process)), task(std::move(task)), topic(std::move(topic)),
      publishes(publishes), type(std::move(type))
{
}

nlohmann::json TopicUse::to_json() const
{
    return {{"process", process},
            {"task", task},
            {"topic", topic},
            {"publishes", publishes},
            {"type", type}};
}

TopicUse TopicUse::from_json(const nlohmann::json &value)
{
    return {value.at("process").get<std::string>(), value.at("task").get<std::string>(),
            value.at("topic").get<std::string>(), value.at("publishes").get<bool>(),
            value.at("type").get<std::string>()};
}

void check_chain_links(const ChainConfig &chain, const std::vector<TopicUse> &uses)
{
    const auto fail = [&](const std::string &what)
    { throw std::invalid_argument("Stack: chain " + chain.name + " " + what); };

    const auto &path = chain.topics;
    for (const auto &topic : path)
    {
        if (!is_used(uses, topic, true) && !is_used(uses, topic, false))
        {
            fail("has a topic no task uses: " + topic);
        }
    }
    if (!is_used(uses, path.front(), true))
    {
        fail("has no task that publishes its first topic, " + path.front());
    }
    for (uint_t k = 0; k + 1 < path.size(); ++k)
    {
        if (!has_hop(uses, path[k], path[k + 1]))
        {
            fail("has no task that reads " + path[k] + " and publishes " + path[k + 1]);
        }
    }
    if (!is_used(uses, path.back(), false))
    {
        fail("has no task that reads its last topic, " + path.back());
    }
}

void check_topic_types(const std::vector<TopicUse> &uses)
{
    // the first use of each topic that has a type
    std::map<std::string, const TopicUse *> first;
    for (const auto &use : uses)
    {
        if (use.type.empty())
        {
            continue;
        }
        const auto *known = first.emplace(use.topic, &use).first->second;
        if (known->type != use.type)
        {
            throw std::invalid_argument(
                "Stack: topic " + use.topic + " is used with two types of message: " + known->type +
                " by task " + known->task + ", and " + use.type + " by task " + use.task);
        }
    }
}

std::vector<std::string> crossing_topics(const std::vector<TopicUse> &uses)
{
    std::set<std::string> crossing;
    for (const auto &use : uses)
    {
        const bool read_elsewhere =
            use.publishes && std::any_of(uses.begin(), uses.end(),
                                         [&](const TopicUse &other) {
                                             return !other.publishes && other.topic == use.topic &&
                                                    other.process != use.process;
                                         });
        if (read_elsewhere)
        {
            crossing.insert(use.topic);
        }
    }
    return {crossing.begin(), crossing.end()};
}

} // namespace impl
} // namespace runtime
} // namespace bitsim
