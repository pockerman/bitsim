#include "bitsim/utils/io/urdf_file_reader.h"
#include "bitsim/bitsim_config.h"

#ifdef BITSIM_LOG
#include "bitsim/utils/logger.h"
#endif

#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/xml_parser.hpp>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <functional>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <system_error>

namespace bitsim
{
namespace utils::io
{

namespace
{

namespace pt = boost::property_tree;

// The name under which PropertyTree keeps the attributes of an element
const std::string ATTRIBUTES = "<xmlattr>";
const std::string XACRO_PREFIX = "xacro:";

const std::set<std::string> ROBOT_ELEMENTS{"material", "link", "joint"};
const std::set<std::string> LINK_ELEMENTS{"inertial", "visual", "collision"};
const std::set<std::string> JOINT_ELEMENTS{"origin", "parent",   "child", "axis",
                                           "limit",  "dynamics", "mimic"};

// An element that may not be there, or null. The names are not paths, so a dot in one is no
// separator
const pt::ptree *find_child(const pt::ptree &element, const std::string &name)
{
    const auto child = element.find(name);
    return child == element.not_found() ? nullptr : &child->second;
}

const pt::ptree &required_child(const pt::ptree &element, const std::string &name)
{
    const pt::ptree *child = find_child(element, name);
    if (child == nullptr)
    {
        throw std::invalid_argument("URDF: <" + name + "> is missing");
    }
    return *child;
}

std::optional<std::string> optional_attribute(const pt::ptree &element, const std::string &name)
{
    const pt::ptree *attributes = find_child(element, ATTRIBUTES);
    const pt::ptree *attribute = attributes ? find_child(*attributes, name) : nullptr;
    return attribute ? std::optional<std::string>(attribute->data()) : std::nullopt;
}

std::string attribute(const pt::ptree &element, const std::string &name)
{
    const auto value = optional_attribute(element, name);
    if (!value)
    {
        throw std::invalid_argument("URDF: the attribute " + name + " is missing");
    }
    return *value;
}

// Unlike a stream or std::stod, this does not depend on the locale
real_t to_number(const std::string &text, const std::string &name)
{
    const bool has_plus = text.size() > 1 && text[0] == '+' && text[1] != '-';
    const char *begin = text.data() + (has_plus ? 1 : 0);
    const char *end = text.data() + text.size();
    real_t value = 0.0;
    const auto result = std::from_chars(begin, end, value);
    if (result.ec != std::errc{} || result.ptr != end || !std::isfinite(value))
    {
        throw std::invalid_argument("URDF: " + name + " has '" + text + "', which is not a number");
    }
    return value;
}

// Exactly N numbers, separated by blanks
template <int_t N> Mat<real_t, N, 1> to_numbers(const std::string &text, const std::string &name)
{
    Mat<real_t, N, 1> values;
    std::istringstream stream(text);
    std::string word;
    int_t n = 0;
    while (stream >> word)
    {
        if (n < N)
        {
            values(n) = to_number(word, name);
        }
        ++n;
    }
    if (n != N)
    {
        throw std::invalid_argument("URDF: " + name + " must have " + std::to_string(N) +
                                    " numbers, not '" + text + "'");
    }
    return values;
}

real_t number(const pt::ptree &element, const std::string &name)
{
    return to_numbers<1>(attribute(element, name), name)(0);
}

real_t number_or(const pt::ptree &element, const std::string &name, real_t default_value)
{
    const auto text = optional_attribute(element, name);
    return text ? to_numbers<1>(*text, name)(0) : default_value;
}

RealColVec3d vector_or(const pt::ptree &element, const std::string &name,
                       const RealColVec3d &default_value)
{
    const auto text = optional_attribute(element, name);
    return text ? RealColVec3d(to_numbers<3>(*text, name)) : default_value;
}

URDFOrigin read_origin(const pt::ptree &element)
{
    URDFOrigin result;
    if (const pt::ptree *origin = find_child(element, "origin"))
    {
        result.xyz = vector_or(*origin, "xyz", result.xyz);
        result.rpy = vector_or(*origin, "rpy", result.rpy);
    }
    return result;
}

URDFGeometry read_box(const pt::ptree &shape)
{
    return URDFBox(to_numbers<3>(attribute(shape, "size"), "size"));
}

URDFGeometry read_cylinder(const pt::ptree &shape)
{
    return URDFCylinder(number(shape, "radius"), number(shape, "length"));
}

URDFGeometry read_sphere(const pt::ptree &shape) { return URDFSphere(number(shape, "radius")); }

URDFGeometry read_mesh(const pt::ptree &shape)
{
    return URDFMesh(attribute(shape, "filename"), vector_or(shape, "scale", RealColVec3d::Ones()));
}

const std::map<std::string, std::function<URDFGeometry(const pt::ptree &)>> SHAPE_READERS{
    {"box", read_box}, {"cylinder", read_cylinder}, {"sphere", read_sphere}, {"mesh", read_mesh}};

URDFGeometry read_geometry(const pt::ptree &element)
{
    for (const auto &[name, shape] : required_child(element, "geometry"))
    {
        const auto reader = SHAPE_READERS.find(name);
        if (reader != SHAPE_READERS.end())
        {
            return reader->second(shape);
        }
        if (name != ATTRIBUTES)
        {
            throw std::invalid_argument("URDF: there is no shape '" + name + "'");
        }
    }
    throw std::invalid_argument("URDF: <geometry> has no shape");
}

URDFMaterial read_material(const pt::ptree &element)
{
    URDFMaterial result{optional_attribute(element, "name").value_or("")};
    if (const pt::ptree *color = find_child(element, "color"))
    {
        result.color = to_numbers<4>(attribute(*color, "rgba"), "rgba");
    }
    if (const pt::ptree *texture = find_child(element, "texture"))
    {
        result.texture = attribute(*texture, "filename");
    }
    return result;
}

URDFInertial read_inertial(const pt::ptree &element)
{
    URDFInertial result;
    result.origin = read_origin(element);
    result.mass = number(required_child(element, "mass"), "value");
    const pt::ptree &inertia = required_child(element, "inertia");
    const real_t ixy = number_or(inertia, "ixy", 0.0);
    const real_t ixz = number_or(inertia, "ixz", 0.0);
    const real_t iyz = number_or(inertia, "iyz", 0.0);
    result.inertia << number(inertia, "ixx"), ixy, ixz, //
        ixy, number(inertia, "iyy"), iyz,               //
        ixz, iyz, number(inertia, "izz");
    return result;
}

URDFVisual read_visual(const pt::ptree &element)
{
    URDFVisual result{read_geometry(element), read_origin(element)};
    result.name = optional_attribute(element, "name").value_or("");
    if (const pt::ptree *material = find_child(element, "material"))
    {
        result.material = read_material(*material);
    }
    return result;
}

URDFCollision read_collision(const pt::ptree &element)
{
    return {read_geometry(element), read_origin(element),
            optional_attribute(element, "name").value_or("")};
}

URDFLink read_link(const pt::ptree &element)
{
    URDFLink result(attribute(element, "name"));
    if (const pt::ptree *inertial = find_child(element, "inertial"))
    {
        result.inertial = read_inertial(*inertial);
    }
    for (const auto &[name, child] : element)
    {
        if (name == "visual")
        {
            result.visuals.push_back(read_visual(child));
        }
        else if (name == "collision")
        {
            result.collisions.push_back(read_collision(child));
        }
    }
    return result;
}

void read_joint_options(const pt::ptree &element, URDFJoint &joint)
{
    if (const pt::ptree *axis = find_child(element, "axis"))
    {
        joint.axis = vector_or(*axis, "xyz", joint.axis);
    }
    if (const pt::ptree *limit = find_child(element, "limit"))
    {
        joint.limit = URDFLimit{number_or(*limit, "lower", 0.0), number_or(*limit, "upper", 0.0),
                                number(*limit, "effort"), number(*limit, "velocity")};
    }
    if (const pt::ptree *dynamics = find_child(element, "dynamics"))
    {
        joint.dynamics = URDFDynamics{number_or(*dynamics, "damping", 0.0),
                                      number_or(*dynamics, "friction", 0.0)};
    }
    if (const pt::ptree *mimic = find_child(element, "mimic"))
    {
        joint.mimic = URDFMimic{attribute(*mimic, "joint"), number_or(*mimic, "multiplier", 1.0),
                                number_or(*mimic, "offset", 0.0)};
    }
}

URDFJoint read_joint(const pt::ptree &element)
{
    URDFJoint result(attribute(element, "name"), urdf_joint_type(attribute(element, "type")),
                     attribute(required_child(element, "parent"), "link"),
                     attribute(required_child(element, "child"), "link"));
    result.origin = read_origin(element);
    read_joint_options(element, result);
    return result;
}

// The elements that are not known, each after the prefix
void list_ignored(const pt::ptree &element, const std::set<std::string> &known,
                  const std::string &prefix, std::vector<std::string> &ignored)
{
    for (const auto &[name, child] : element)
    {
        if (name != ATTRIBUTES && !known.contains(name))
        {
            ignored.push_back(prefix + name);
        }
    }
}

// Read one element of the robot, with its name in the message if that fails
template <typename Reader>
auto read_named(const std::string &kind, const pt::ptree &element, Reader reader)
{
    try
    {
        return reader(element);
    }
    catch (const std::invalid_argument &error)
    {
        throw std::invalid_argument(kind + " '" + optional_attribute(element, "name").value_or("") +
                                    "': " + error.what());
    }
}

void check_no_xacro(const pt::ptree &robot)
{
    if (std::any_of(robot.begin(), robot.end(),
                    [](const auto &child) { return child.first.starts_with(XACRO_PREFIX); }))
    {
        throw std::invalid_argument("URDF: the file has xacro macros; run xacro on it first");
    }
}

URDFModel read_robot(const pt::ptree &document, std::vector<std::string> &ignored)
{
    const pt::ptree &robot = required_child(document, "robot");
    check_no_xacro(robot);
    URDFModel model(attribute(robot, "name"));
    list_ignored(robot, ROBOT_ELEMENTS, "", ignored);
    for (const auto &[name, element] : robot)
    {
        if (name == "material")
        {
            model.add_material(read_named(name, element, read_material));
        }
        else if (name == "link")
        {
            const URDFLink link = read_named(name, element, read_link);
            model.add_link(link);
            list_ignored(element, LINK_ELEMENTS, "link '" + link.name + "': ", ignored);
        }
        else if (name == "joint")
        {
            const URDFJoint joint = read_named(name, element, read_joint);
            model.add_joint(joint);
            list_ignored(element, JOINT_ELEMENTS, "joint '" + joint.name + "': ", ignored);
        }
    }
    model.check_tree();
    return model;
}

pt::ptree read_document(std::istream &stream)
{
    pt::ptree document;
    try
    {
        pt::read_xml(stream, document,
                     pt::xml_parser::no_comments | pt::xml_parser::trim_whitespace);
    }
    catch (const pt::xml_parser_error &error)
    {
        throw std::invalid_argument("URDF: line " + std::to_string(error.line()) + ": " +
                                    error.message());
    }
    return document;
}

void warn_ignored(const std::string &filename, const std::vector<std::string> &ignored)
{
#ifdef BITSIM_LOG
    for (const auto &element : ignored)
    {
        BITSIM_LOG_WARN << filename << ": ignored " << element;
    }
#else
    static_cast<void>(filename);
    static_cast<void>(ignored);
#endif
}

} // namespace

URDFReader::URDFReader(const std::filesystem::path &filename)
    : FileReaderBase(filename.string(), FileFormats::Type::URDF), model_(), ignored_()
{
}

void URDFReader::open()
{
    // The base class does not report a file that is missing, or aborts in a Debug build
    if (!std::filesystem::is_regular_file(get_file_path()))
    {
        throw std::runtime_error("There is no URDF file " + get_filename());
    }
    close();
    FileReaderBase::open();
    if (!is_open())
    {
        throw std::runtime_error("Cannot open the URDF file " + get_filename());
    }

    model_.reset();
    ignored_.clear();
    try
    {
        model_ = read_robot(read_document(get_file_stream()), ignored_);
    }
    catch (const std::invalid_argument &error)
    {
        throw std::invalid_argument(get_filename() + ": " + error.what());
    }
    warn_ignored(get_filename(), ignored_);
}

const URDFModel &URDFReader::model() const
{
    if (!model_)
    {
        throw std::logic_error("The URDF file is not read. Have you called open()?");
    }
    return *model_;
}

} // namespace utils::io
} // namespace bitsim
