#include "bitsim/utils/io/urdf_file_writer.h"

#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/xml_parser.hpp>

#include <array>
#include <charconv>
#include <chrono>
#include <ctime>
#include <sstream>
#include <stdexcept>
#include <string>

namespace bitsim
{
namespace utils::io
{

namespace
{

namespace pt = boost::property_tree;

const std::string XML_DECLARATION = "<?xml version=\"1.0\" encoding=\"utf-8\"?>\n";
constexpr uint_t INDENTATION = 2;

// Enough for any real_t
constexpr uint_t MAX_NUMBER_LENGTH = 32;

// The shortest text that is read back as the same number
std::string to_text(real_t value)
{
    std::array<char, MAX_NUMBER_LENGTH> buffer{};
    const auto result = std::to_chars(buffer.data(), buffer.data() + buffer.size(), value);
    return std::string(buffer.data(), result.ptr);
}

template <typename Derived> std::string vector_to_text(const MatExpr<Derived> &values)
{
    std::string text;
    for (index_t i = 0; i < values.size(); ++i)
    {
        text += (i == 0 ? "" : " ") + to_text(values(i));
    }
    return text;
}

// A new last child, whose name is not taken as a path
pt::ptree &add_element(pt::ptree &parent, const std::string &name)
{
    return parent.push_back({name, pt::ptree()})->second;
}

void set_attribute(pt::ptree &element, const std::string &name, const std::string &value)
{
    element.put("<xmlattr>." + name, value);
}

void set_attribute(pt::ptree &element, const std::string &name, real_t value)
{
    set_attribute(element, name, to_text(value));
}

void add_origin(pt::ptree &parent, const URDFOrigin &origin)
{
    pt::ptree &element = add_element(parent, "origin");
    set_attribute(element, "xyz", vector_to_text(origin.xyz));
    set_attribute(element, "rpy", vector_to_text(origin.rpy));
}

// Adds the element of a shape, whichever it is
struct ShapeWriter
{
    pt::ptree &parent;

    void operator()(const URDFBox &box) const
    {
        set_attribute(add_element(parent, "box"), "size", vector_to_text(box.size));
    }

    void operator()(const URDFCylinder &cylinder) const
    {
        pt::ptree &element = add_element(parent, "cylinder");
        set_attribute(element, "radius", cylinder.radius);
        set_attribute(element, "length", cylinder.length);
    }

    void operator()(const URDFSphere &sphere) const
    {
        set_attribute(add_element(parent, "sphere"), "radius", sphere.radius);
    }

    void operator()(const URDFMesh &mesh) const
    {
        pt::ptree &element = add_element(parent, "mesh");
        set_attribute(element, "filename", mesh.filename);
        set_attribute(element, "scale", vector_to_text(mesh.scale));
    }
};

void add_material(pt::ptree &parent, const URDFMaterial &material)
{
    pt::ptree &element = add_element(parent, "material");
    set_attribute(element, "name", material.name);
    if (material.color)
    {
        set_attribute(add_element(element, "color"), "rgba", vector_to_text(*material.color));
    }
    if (material.texture)
    {
        set_attribute(add_element(element, "texture"), "filename", *material.texture);
    }
}

void add_inertial(pt::ptree &parent, const URDFInertial &inertial)
{
    pt::ptree &element = add_element(parent, "inertial");
    add_origin(element, inertial.origin);
    set_attribute(add_element(element, "mass"), "value", inertial.mass);
    pt::ptree &inertia = add_element(element, "inertia");
    set_attribute(inertia, "ixx", inertial.inertia(0, 0));
    set_attribute(inertia, "ixy", inertial.inertia(0, 1));
    set_attribute(inertia, "ixz", inertial.inertia(0, 2));
    set_attribute(inertia, "iyy", inertial.inertia(1, 1));
    set_attribute(inertia, "iyz", inertial.inertia(1, 2));
    set_attribute(inertia, "izz", inertial.inertia(2, 2));
}

// What a visual and a collision shape have in common
template <typename Shape>
pt::ptree &add_shape(pt::ptree &parent, const std::string &kind, const Shape &shape)
{
    pt::ptree &element = add_element(parent, kind);
    if (!shape.name.empty())
    {
        set_attribute(element, "name", shape.name);
    }
    add_origin(element, shape.origin);
    std::visit(ShapeWriter{add_element(element, "geometry")}, shape.geometry);
    return element;
}

void add_link(pt::ptree &robot, const URDFLink &link)
{
    pt::ptree &element = add_element(robot, "link");
    set_attribute(element, "name", link.name);
    if (link.inertial)
    {
        add_inertial(element, *link.inertial);
    }
    for (const auto &visual : link.visuals)
    {
        pt::ptree &shape = add_shape(element, "visual", visual);
        if (visual.material)
        {
            add_material(shape, *visual.material);
        }
    }
    for (const auto &collision : link.collisions)
    {
        add_shape(element, "collision", collision);
    }
}

void add_joint_options(pt::ptree &element, const URDFJoint &joint)
{
    if (joint.limit)
    {
        pt::ptree &limit = add_element(element, "limit");
        set_attribute(limit, "lower", joint.limit->lower);
        set_attribute(limit, "upper", joint.limit->upper);
        set_attribute(limit, "effort", joint.limit->effort);
        set_attribute(limit, "velocity", joint.limit->velocity);
    }
    if (joint.dynamics)
    {
        pt::ptree &dynamics = add_element(element, "dynamics");
        set_attribute(dynamics, "damping", joint.dynamics->damping);
        set_attribute(dynamics, "friction", joint.dynamics->friction);
    }
    if (joint.mimic)
    {
        pt::ptree &mimic = add_element(element, "mimic");
        set_attribute(mimic, "joint", joint.mimic->joint);
        set_attribute(mimic, "multiplier", joint.mimic->multiplier);
        set_attribute(mimic, "offset", joint.mimic->offset);
    }
}

void add_joint(pt::ptree &robot, const URDFJoint &joint)
{
    pt::ptree &element = add_element(robot, "joint");
    set_attribute(element, "name", joint.name);
    set_attribute(element, "type", to_string(joint.type));
    add_origin(element, joint.origin);
    set_attribute(add_element(element, "parent"), "link", joint.parent);
    set_attribute(add_element(element, "child"), "link", joint.child);
    set_attribute(add_element(element, "axis"), "xyz", vector_to_text(joint.axis));
    add_joint_options(element, joint);
}

pt::ptree to_document(const URDFModel &model)
{
    pt::ptree document;
    pt::ptree &robot = add_element(document, "robot");
    set_attribute(robot, "name", model.name());
    for (const auto &material : model.materials())
    {
        add_material(robot, material);
    }
    for (const auto &link : model.links())
    {
        add_link(robot, link);
    }
    for (const auto &joint : model.joints())
    {
        add_joint(robot, joint);
    }
    return document;
}

// The document without the declaration, which PropertyTree always writes, on a line of its own
std::string to_xml(const pt::ptree &document)
{
    std::ostringstream stream;
    pt::write_xml(stream, document, pt::xml_writer_make_settings<std::string>(' ', INDENTATION));
    const std::string text = stream.str();
    return text.substr(text.find('\n') + 1);
}

} // namespace

URDFWriter::URDFWriter(const std::filesystem::path &filename)
    : FileWriterBase(filename.string(), FileFormats::Type::URDF)
{
}

void URDFWriter::open()
{
    FileWriterBase::open();
    has_robot_ = false;
    get_file_stream() << XML_DECLARATION;
}

void URDFWriter::write_header()
{
    if (!is_open())
    {
        throw std::logic_error("File " + file_name_ + " is not open");
    }
    const std::time_t now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
    std::string date = std::ctime(&now);
    date.pop_back(); // its end of line
    get_file_stream() << "<!-- File Generated by bitsim at: " << date << " -->\n";
}

void URDFWriter::write(const URDFModel &model, bool with_header)
{
    if (!is_open())
    {
        throw std::logic_error("File " + file_name_ + " is not open");
    }
    if (has_robot_)
    {
        throw std::logic_error("File " + file_name_ + " has a robot already");
    }
    model.check_tree();
    const std::string xml = to_xml(to_document(model));

    if (with_header)
    {
        write_header();
    }
    has_robot_ = true;
    if (!(get_file_stream() << xml << std::flush))
    {
        throw std::runtime_error("Cannot write the robot to " + file_name_);
    }
}

} // namespace utils::io
} // namespace bitsim
