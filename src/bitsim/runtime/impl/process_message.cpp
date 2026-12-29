#include "bitsim/runtime/impl/process_message.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/runtime/message_registry.h"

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

using json = nlohmann::json;

std::string to_bytes(const json &value)
{
    std::string bytes;
    json::to_msgpack(value, bytes);
    return bytes;
}

json write_chains(const std::vector<ChainMark> &chains)
{
    auto marks = json::array();
    for (const auto &mark : chains)
    {
        marks.push_back({mark.chain, mark.position, mark.oldest, mark.newest});
    }
    return marks;
}

std::vector<ChainMark> read_chains(const json &marks)
{
    std::vector<ChainMark> chains;
    for (const auto &mark : marks)
    {
        chains.emplace_back(mark.at(0).get<uint_t>(), mark.at(1).get<uint_t>(),
                            mark.at(2).get<Time>(), mark.at(3).get<Time>());
    }
    return chains;
}

} // namespace

ProcessMessage::ProcessMessage(std::string process, std::string topic, std::string type,
                               StoredMessage stored, Time published)
    : process(std::move(process)), topic(std::move(topic)), type(std::move(type)),
      stored(std::move(stored)), published(published)
{
}

// The keys are one letter each: they go with every message
std::string encode(const ProcessMessage &message, std::type_index type)
{
    const auto value = to_bytes(MessageRegistry::to_json(type, message.stored.data.get()));
    return to_bytes({{"p", message.process},
                     {"t", message.topic},
                     {"y", message.type},
                     {"s", message.stored.stamp},
                     {"o", message.stored.origin},
                     {"n", message.stored.sequence},
                     {"c", write_chains(message.stored.chains)},
                     {"l", message.published},
                     {"v", json::binary({value.begin(), value.end()})}});
}

ProcessMessage decode(const std::string &bytes)
{
    try
    {
        const auto fields = json::from_msgpack(bytes);
        StoredMessage stored(nullptr, fields.at("s").get<real_t>(), fields.at("o").get<Time>(),
                             fields.at("n").get<uint_t>());
        stored.chains = read_chains(fields.at("c"));
        ProcessMessage message(fields.at("p").get<std::string>(), fields.at("t").get<std::string>(),
                               fields.at("y").get<std::string>(), std::move(stored),
                               fields.at("l").get<Time>());
        const auto &value = fields.at("v").get_binary();
        message.value.assign(value.begin(), value.end());
        return message;
    }
    catch (const json::exception &error)
    {
        throw std::invalid_argument(
            std::string("Stack: what arrived on the transport is not a message of a stack: ") +
            error.what());
    }
}

std::shared_ptr<const void> decode_value(const ProcessMessage &message, std::type_index type)
{
    const auto &expected = MessageRegistry::name(type);
    if (message.type != expected)
    {
        throw std::invalid_argument("Stack: topic " + message.topic +
                                    " is used with two types of "
                                    "message: process " +
                                    message.process + " publishes " + message.type + ", and " +
                                    expected + " is read");
    }
    try
    {
        return MessageRegistry::from_json(type, json::from_msgpack(message.value));
    }
    catch (const json::exception &error)
    {
        throw std::invalid_argument("Stack: a message on topic " + message.topic +
                                    " from process " + message.process +
                                    " cannot be read: " + error.what());
    }
}

} // namespace impl
} // namespace runtime
} // namespace bitsim
