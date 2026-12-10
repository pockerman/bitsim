#include "bitsim/sensors/messages/message_base.h"

#include "bitsim/network/messages.h"

namespace bitsim
{
namespace sensors
{

bool MessageBase::read_header(const nlohmann::json &message)
{
    const auto header = network::MessageHeader::read(message);
    if (!header)
    {
        return false;
    }
    seq = header->seq;
    t = header->t;
    source_timestamp = header->stamp ? *header->stamp : received_timestamp;
    return true;
}

} // namespace sensors
} // namespace bitsim
