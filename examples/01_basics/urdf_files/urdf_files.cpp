/**
 * Reading, changing and writing a robot as a URDF file: a leg with three joints.
 */
#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/origin.h"
#include "bitsim/geometry/pose.h"
#include "bitsim/rigid_bodies/link.h"
#include "bitsim/utils/io/print_utils.h"
#include "bitsim/utils/io/urdf_file_reader.h"
#include "bitsim/utils/io/urdf_file_writer.h"
#include "bitsim/utils/io/urdf_model.h"

#include <exception>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>

namespace urdf_files
{

using bitsim::real_t;
using bitsim::RealColVec3d;
using bitsim::geometry::Pose;
using bitsim::rb::Link;
using bitsim::utils::io::print_number;
using bitsim::utils::io::print_title;
using bitsim::utils::io::URDFModel;
using bitsim::utils::io::URDFReader;
using bitsim::utils::io::URDFWriter;

const std::string LEG_FILE = "bitsim_leg.urdf";
const std::string HEAVIER_FILE = "bitsim_leg_heavier.urdf";

// What the shank gains, for example with a motor fixed to it [kg]
constexpr real_t ADDED_MASS = 0.8;

URDFModel read(const std::filesystem::path &path)
{
    URDFReader reader(path);
    reader.open();
    return URDFModel::read(reader);
}

// A link and everything that hangs from it, with where the links are when the joints are at zero
void print_tree(const URDFModel &robot, const Link &link, const Pose &pose,
                const std::string &indent)
{
    const RealColVec3d &p = pose.position;
    std::cout << indent << link.name << " at (" << p.x() << ", " << p.y() << ", " << p.z()
              << ") m\n";
    for (const auto &joint : robot.child_joints(link.name))
    {
        std::cout << indent << "  " << joint.name << ", " << to_string(joint.type) << "\n";
        print_tree(robot, robot.link(joint.child), pose * to_pose(joint.origin), indent + "    ");
    }
}

// The robot with a heavier shank. Its inertia grows in proportion, as if the mass were spread
// over it
URDFModel with_heavier_shank(URDFModel robot)
{
    Link shank = robot.link("shank");
    auto &inertial = shank.inertial.value();
    inertial.inertia *= (inertial.mass + ADDED_MASS) / inertial.mass;
    inertial.mass += ADDED_MASS;
    return robot.replace_link(shank);
}

void run()
{
    print_title("1. Read a robot");
    const URDFModel leg = read(std::filesystem::path(bitsim::consts::ROBOTS_DIR) / LEG_FILE);
    std::cout << "  " << LEG_FILE << " describes " << leg.name() << "\n";
    print_number("links", static_cast<real_t>(leg.links().size()));
    print_number("joints", static_cast<real_t>(leg.joints().size()));
    print_number("mass [kg]", leg.mass());

    print_title("2. Its links and joints");
    print_tree(leg, leg.root(), Pose{}, "  ");

    print_title("3. Change it, and write it");
    URDFWriter writer(HEAVIER_FILE);
    writer.open();
    with_heavier_shank(leg).write(writer);
    writer.close();
    std::cout << "  written to " << HEAVIER_FILE << "\n";

    const URDFModel heavier = read(HEAVIER_FILE);
    print_number("mass, read back [kg]", heavier.mass());

    print_title("4. A file that is wrong");
    try
    {
        URDFModel broken = leg;
        broken.add_link(Link("toes")); // and no joint that holds them
        broken.check_tree();
    }
    catch (const std::invalid_argument &error)
    {
        std::cout << "  " << error.what() << "\n";
    }
}

} // namespace urdf_files

int main()
{
    try
    {
        urdf_files::run();
        return 0;
    }
    catch (const std::exception &e)
    {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
}
