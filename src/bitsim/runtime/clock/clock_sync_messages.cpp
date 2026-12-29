#include "bitsim/runtime/clock/clock_sync_messages.h"
#include "bitsim/extern/nlohmann/json/json.hpp"

namespace bitsim
{
namespace runtime
{

nlohmann::json ClockSyncRequest::to_json() const { return {{"client", client}, {"t1", t1}}; }

ClockSyncRequest ClockSyncRequest::from_json(const nlohmann::json &value)
{
    return {value.at("client").get<std::string>(), value.at("t1").get<real_t>()};
}

nlohmann::json ClockSyncResponse::to_json() const
{
    return {{"client", client}, {"t1", t1}, {"t2", t2}, {"t3", t3}};
}

ClockSyncResponse ClockSyncResponse::from_json(const nlohmann::json &value)
{
    return {value.at("client").get<std::string>(), value.at("t1").get<real_t>(),
            value.at("t2").get<real_t>(), value.at("t3").get<real_t>()};
}

} // namespace runtime
} // namespace bitsim
