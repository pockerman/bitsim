#ifndef BITSIM_UTILS_FIND_NAMED_H
#define BITSIM_UTILS_FIND_NAMED_H

/**
 * \file
 * \brief Finding an item of a vector by its name.
 */

#include "bitsim/bitsim_types.h"

#include <algorithm>
#include <iterator>
#include <optional>
#include <string>
#include <vector>

namespace bitsim
{
namespace utils
{

///
/// @brief The name of an item: its member name, or that of its member config
///
template <typename T> const std::string &name_of(const T &item)
{
    if constexpr (requires { item.name; })
    {
        return item.name;
    }
    else
    {
        return item.config.name;
    }
}

///
/// @brief The index of the first item of that name, or none
///
template <typename T>
std::optional<uint_t> find_named(const std::vector<T> &items, const std::string &name)
{
    const auto found = std::find_if(items.begin(), items.end(),
                                    [&name](const T &item) { return name_of(item) == name; });
    if (found == items.end())
    {
        return std::nullopt;
    }
    return static_cast<uint_t>(std::distance(items.begin(), found));
}

} // namespace utils
} // namespace bitsim

#endif // BITSIM_UTILS_FIND_NAMED_H
