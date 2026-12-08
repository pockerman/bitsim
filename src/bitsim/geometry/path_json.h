#ifndef BITSIM_GEOMETRY_PATH_JSON_H
#define BITSIM_GEOMETRY_PATH_JSON_H
/**
 * \file
 * \brief Segments and paths in JSON, and paths in JSON files.
 *
 * A path is its segments, in order, each from a to b, with x and y in [m]:
 *
 * \code{.json}
 * {
 *   "segments": [
 *     {"a": [0.0, 0.0], "b": [2.0, 0.0]},
 *     {"a": [2.0, 0.0], "b": [2.0, 1.5]}
 *   ]
 * }
 * \endcode
 *
 * As in Path, one segment need not start where the one before it ends. Other keys of the
 * path, e.g. a name, are left as they are.
 */
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/geometry/path.h"

#include <string>

namespace bitsim
{
namespace geometry
{

///
/// @brief The segment as {"a": [x, y], "b": [x, y]}
///
void to_json(nlohmann::json &j, const Segment &segment);

///
/// @brief The segment of {"a": [x, y], "b": [x, y]}
/// \throws std::invalid_argument if a or b is missing, or is not two finite numbers
///
void from_json(const nlohmann::json &j, Segment &segment);

///
/// @brief The path as {"segments": [...]}
///
void to_json(nlohmann::json &j, const Path &path);

///
/// @brief The path of {"segments": [...]}
/// \throws std::invalid_argument if there is no list of segments, or a segment is not one; the
/// message says which
///
void from_json(const nlohmann::json &j, Path &path);

///
/// @brief The path in a JSON file
/// \throws std::runtime_error if the file can't be read
/// \throws std::invalid_argument if it is not JSON, or not a path; the message names the file
///
Path read_path(const std::string &filename);

///
/// @brief Write the path to a JSON file, replacing what the file had. The coordinates are
/// written in full, so read_path gives back the same path
/// \throws std::runtime_error if the file can't be written
///
void write_path(const std::string &filename, const Path &path);

} // namespace geometry
} // namespace bitsim

#endif
