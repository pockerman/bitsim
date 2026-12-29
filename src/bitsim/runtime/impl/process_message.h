#ifndef BITSIM_RUNTIME_IMPL_PROCESS_MESSAGE_H
#define BITSIM_RUNTIME_IMPL_PROCESS_MESSAGE_H

/**
 * \file
 * \brief A message between two processes of a stack, as bytes: MessagePack of its value, and around
 * it what a StackModel keeps of a message.
 */

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/impl/stack_messages.h"
#include "bitsim/runtime/impl/stack_time.h"

#include <memory>
#include <string>
#include <typeindex>

namespace bitsim
{
namespace runtime
{
namespace impl
{

///
/// @brief A message that left a process, or arrived from one. Its times are true times, which the
/// processes share: they run on one computer, from the same time 0
///
struct ProcessMessage
{
    ProcessMessage(std::string process, std::string topic, std::string type, StoredMessage stored,
                   Time published);

    // the process it comes from, its topic and the name of its type in the MessageRegistry
    std::string process;
    std::string topic;
    std::string type;
    // its data is none once decoded: decode_value() gives it. Its sequence counts the messages of
    // its process on its topic
    StoredMessage stored;
    Time published;
    // the value, as bytes
    std::string value;
};

///
/// @brief The bytes of a message whose data is of the C++ type given
/// @throws std::invalid_argument for a type that is not registered
///
std::string encode(const ProcessMessage &message, std::type_index type);

///
/// @brief The message in the bytes, its value still as bytes: most of what arrives on a stack's
/// transport may be for other processes
/// @throws std::invalid_argument if they are not a message
///
ProcessMessage decode(const std::string &bytes);

///
/// @brief The value of a decoded message, for a subscriber to the C++ type given
/// @throws std::invalid_argument if the message is of another type, or its value is not one
///
std::shared_ptr<const void> decode_value(const ProcessMessage &message, std::type_index type);

} // namespace impl
} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_IMPL_PROCESS_MESSAGE_H
