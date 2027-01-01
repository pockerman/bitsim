#include "bitsim/utils/io/urdf_model.h"
#include "bitsim/utils/find_named.h"
#include "bitsim/utils/require.h"

#include <algorithm>
#include <iterator>
#include <set>
#include <stdexcept>

namespace bitsim
{
namespace utils::io
{

namespace
{

template <typename Item>
void check_new_name(const std::vector<Item> &items, const std::string &name,
                    const std::string &kind)
{
    require(!name.empty(), "a " + kind + " without a name");
    require(!find_named(items, name), "two of the name '" + name + "', a " + kind);
}

template <typename Item>
uint_t index_of(const std::vector<Item> &items, const std::string &name, const std::string &kind)
{
    const auto index = find_named(items, name);
    if (!index)
    {
        throw std::out_of_range("URDF: there is no " + kind + " '" + name + "'");
    }
    return *index;
}

} // namespace

URDFModel::URDFModel(const std::string &name) : elements_{name}
{
    require(!elements_.name.empty(), "a robot without a name");
}

URDFModel URDFModel::read(URDFReader &reader)
{
    const URDFElements elements = reader.read();
    try
    {
        URDFModel model(elements.name);
        model.elements_.ignored = elements.ignored;
        for (const auto &material : elements.materials)
        {
            model.add_material(material);
        }
        for (const auto &link : elements.links)
        {
            model.add_link(link);
        }
        for (const auto &joint : elements.joints)
        {
            model.add_joint(joint);
        }
        model.check_tree();
        return model;
    }
    catch (const std::invalid_argument &error)
    {
        throw std::invalid_argument(reader.get_filename() + ": " + error.what());
    }
}

void URDFModel::write(URDFWriter &writer, bool with_header) const
{
    check_tree();
    writer.write(elements_, with_header);
}

URDFModel &URDFModel::add_material(const rb::Material &material)
{
    check_new_name(elements_.materials, material.name, "material");
    rb::check_material(material);
    elements_.materials.push_back(material);
    return *this;
}

URDFModel &URDFModel::add_link(const rb::Link &link)
{
    check_new_name(elements_.links, link.name, "link");
    rb::check_link(link);
    elements_.links.push_back(link);
    return *this;
}

URDFModel &URDFModel::add_joint(const rb::Joint &joint)
{
    check_new_name(elements_.joints, joint.name, "joint");
    rb::check_joint(joint);
    elements_.joints.push_back(joint);
    return *this;
}

URDFModel &URDFModel::replace_link(const rb::Link &link)
{
    rb::check_link(link);
    elements_.links[index_of(elements_.links, link.name, "link")] = link;
    return *this;
}

URDFModel &URDFModel::replace_joint(const rb::Joint &joint)
{
    rb::check_joint(joint);
    elements_.joints[index_of(elements_.joints, joint.name, "joint")] = joint;
    return *this;
}

void URDFModel::check_tree() const
{
    require(!elements_.links.empty(), "the robot '" + elements_.name + "' has no links");

    std::set<std::string> children;
    for (const auto &joint : elements_.joints)
    {
        const std::string where = "the joint '" + joint.name + "'";
        for (const auto &link_name : {joint.parent, joint.child})
        {
            require(find_named(elements_.links, link_name).has_value(),
                    where + " names the link '" + link_name + "', which is not there");
        }
        require(children.insert(joint.child).second,
                "the link '" + joint.child + "' is the child of two joints");
        require(!joint.mimic || find_named(elements_.joints, joint.mimic->joint).has_value(),
                where + " mimics a joint that is not there");
    }

    std::vector<std::string> reached;
    for (const auto &link : elements_.links)
    {
        if (!children.contains(link.name))
        {
            require(reached.empty(), "the links '" + (reached.empty() ? "" : reached.front()) +
                                         "' and '" + link.name + "' are both roots");
            reached.push_back(link.name);
        }
    }

    // Each link has at most one parent, so none is reached twice. Those of a loop are not reached
    for (uint_t i = 0; i < reached.size(); ++i)
    {
        for (const auto &joint : elements_.joints)
        {
            if (joint.parent == reached[i])
            {
                reached.push_back(joint.child);
            }
        }
    }
    require(reached.size() == elements_.links.size(),
            "the joints of '" + elements_.name + "' make a loop");
}

const rb::Link &URDFModel::link(const std::string &name) const
{
    return elements_.links[index_of(elements_.links, name, "link")];
}

const rb::Joint &URDFModel::joint(const std::string &name) const
{
    return elements_.joints[index_of(elements_.joints, name, "joint")];
}

const rb::Link &URDFModel::root() const
{
    check_tree();
    return *std::find_if(elements_.links.begin(), elements_.links.end(),
                         [this](const rb::Link &link)
                         {
                             return std::none_of(elements_.joints.begin(), elements_.joints.end(),
                                                 [&link](const rb::Joint &joint)
                                                 { return joint.child == link.name; });
                         });
}

std::vector<rb::Joint> URDFModel::child_joints(const std::string &link_name) const
{
    std::vector<rb::Joint> result;
    std::copy_if(elements_.joints.begin(), elements_.joints.end(), std::back_inserter(result),
                 [&link_name](const rb::Joint &joint) { return joint.parent == link_name; });
    return result;
}

real_t URDFModel::mass() const
{
    real_t total = 0.0;
    for (const auto &link : elements_.links)
    {
        total += link.inertial ? link.inertial->mass : 0.0;
    }
    return total;
}

} // namespace utils::io
} // namespace bitsim
