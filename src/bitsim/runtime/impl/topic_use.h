#ifndef BITSIM_RUNTIME_IMPL_TOPIC_USE_H
#define BITSIM_RUNTIME_IMPL_TOPIC_USE_H

/**
 * \file
 * \brief What the tasks of a stack publish and read, in whichever process they are, and what can be
 * checked and found from it.
 */

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json_fwd.hpp"
#include "bitsim/runtime/chain_config.h"

#include <string>
#include <vector>

namespace bitsim
{
namespace runtime
{
namespace impl
{

///
/// @brief A task publishes on a topic, or reads it
///
struct TopicUse
{
    TopicUse(std::string process, std::string task, std::string topic, bool publishes,
             std::string type);

    /// @brief As JSON, as it goes from one process to another
    nlohmann::json to_json() const;

    ///
    /// @brief The one that to_json() wrote
    /// @throws nlohmann::json::exception if the JSON is not one
    ///
    static TopicUse from_json(const nlohmann::json &value);

    std::string process;
    std::string task;
    std::string topic;
    bool publishes;
    // its type of message: its name in the MessageRegistry, or that of the C++ type for one not
    // there. Empty for a trigger, which takes any
    std::string type;
};

///
/// @brief Check that a chain can be followed: a task publishes its first topic, a task reads each
/// and publishes the next, and a task reads the last
/// @throws std::invalid_argument if not, saying where it breaks
///
void check_chain_links(const ChainConfig &chain, const std::vector<TopicUse> &uses);

///
/// @brief Check that the tasks agree on the type of each topic
/// @throws std::invalid_argument if two do not, naming them
///
void check_topic_types(const std::vector<TopicUse> &uses);

///
/// @brief The topics published in one process and read in another
///
std::vector<std::string> crossing_topics(const std::vector<TopicUse> &uses);

} // namespace impl
} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_IMPL_TOPIC_USE_H
