#ifndef BITSIM_UTILS_REQUIRE_H
#define BITSIM_UTILS_REQUIRE_H

/**
 * \file
 * \brief Checking what a caller gives.
 */

#include <stdexcept>
#include <string>

namespace bitsim
{
namespace utils
{

///
/// @brief Throw a std::invalid_argument with the message, unless the condition holds
///
inline void require(bool condition, const std::string &message)
{
    if (!condition)
    {
        throw std::invalid_argument(message);
    }
}

} // namespace utils
} // namespace bitsim

#endif // BITSIM_UTILS_REQUIRE_H
