#include "bitsim/geometry/path_json.h"

#include <cmath>
#include <fstream>
#include <stdexcept>

namespace bitsim
{
namespace geometry
{
namespace
{

Segment::Point point(const nlohmann::json &j, const char *name)
{
    if (!j.contains(name))
    {
        throw std::invalid_argument(std::string("it has no ") + name);
    }
    const auto &p = j.at(name);
    if (!p.is_array() || p.size() != 2 || !p[0].is_number() || !p[1].is_number())
    {
        throw std::invalid_argument(std::string("its ") + name + " is not [x, y]: " + p.dump());
    }
    const Segment::Point out{p[0].get<real_t>(), p[1].get<real_t>()};
    if (!std::isfinite(out[0]) || !std::isfinite(out[1]))
    {
        throw std::invalid_argument(std::string("its ") + name + " is not finite: " + p.dump());
    }
    return out;
}

} // namespace

void to_json(nlohmann::json &j, const Segment &segment)
{
    j = nlohmann::json{{"a", segment.a}, {"b", segment.b}};
}

void from_json(const nlohmann::json &j, Segment &segment)
{
    if (!j.is_object())
    {
        throw std::invalid_argument("a segment is {\"a\": [x, y], \"b\": [x, y]}, not " + j.dump());
    }
    segment = Segment{point(j, "a"), point(j, "b")};
}

void to_json(nlohmann::json &j, const Path &path)
{
    j = nlohmann::json{{"segments", path.segments()}};
}

void from_json(const nlohmann::json &j, Path &path)
{
    if (!j.is_object() || !j.contains("segments") || !j.at("segments").is_array())
    {
        throw std::invalid_argument("a path is {\"segments\": [...]}");
    }
    std::vector<Segment> segments;
    const auto &listed = j.at("segments");
    segments.reserve(listed.size());
    for (std::size_t i = 0; i < listed.size(); ++i)
    {
        try
        {
            segments.push_back(listed[i].get<Segment>());
        }
        catch (const std::invalid_argument &e)
        {
            throw std::invalid_argument("segment " + std::to_string(i) + ": " + e.what());
        }
    }
    path = Path(std::move(segments));
}

Path read_path(const std::string &filename)
{
    std::ifstream in(filename);
    if (!in)
    {
        throw std::runtime_error("can't read the path " + filename);
    }
    const auto j = nlohmann::json::parse(in, nullptr, false);
    if (j.is_discarded())
    {
        throw std::invalid_argument(filename + " is not JSON");
    }
    try
    {
        return j.get<Path>();
    }
    catch (const std::invalid_argument &e)
    {
        throw std::invalid_argument(filename + ": " + e.what());
    }
}

void write_path(const std::string &filename, const Path &path)
{
    std::ofstream out(filename);
    if (!out)
    {
        throw std::runtime_error("can't write the path " + filename);
    }
    out << nlohmann::json(path).dump(2) << '\n';
    if (!out)
    {
        throw std::runtime_error("can't write the path " + filename);
    }
}

} // namespace geometry
} // namespace bitsim
