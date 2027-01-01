// URDFReader, URDFWriter and the URDFModel between them, and how FileWriterBase opens a file.
#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/origin.h"
#include "bitsim/geometry/shapes/shape.h"
#include "bitsim/rigid_bodies/joint.h"
#include "bitsim/rigid_bodies/link.h"
#include "bitsim/utils/io/csv_file_writer.h"
#include "bitsim/utils/io/json_file_reader.h"
#include "bitsim/utils/io/urdf_file_reader.h"
#include "bitsim/utils/io/urdf_file_writer.h"
#include "bitsim/utils/io/urdf_model.h"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <variant>

namespace
{

using namespace bitsim::utils::io;
using bitsim::real_t;
using bitsim::RealColVec3d;
using bitsim::RealColVec4d;
namespace fs = std::filesystem;
namespace geometry = bitsim::geometry;
namespace rb = bitsim::rb;

// A directory of its own for each test, with a dot in its name
class URDFFiles : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        const std::string test = ::testing::UnitTest::GetInstance()->current_test_info()->name();
        dir_ = fs::temp_directory_path() / ("bitsim.test_urdf_files." + test);
        fs::remove_all(dir_);
        fs::create_directories(dir_);
    }

    void TearDown() override { fs::remove_all(dir_); }

    fs::path write_text(const std::string &text) const
    {
        const fs::path path = dir_ / "robot.urdf";
        std::ofstream(path) << text;
        return path;
    }

    URDFModel read_text(const std::string &text) const { return read(write_text(text)); }

    static URDFModel read(const fs::path &path)
    {
        URDFReader reader(path);
        reader.open();
        return URDFModel::read(reader);
    }

    // The message of the error that reading the text gives, or nothing if there is none
    std::string error_of(const std::string &text) const
    {
        try
        {
            read_text(text);
        }
        catch (const std::invalid_argument &error)
        {
            return error.what();
        }
        return "";
    }

    fs::path write(const URDFModel &model, const std::string &name) const
    {
        const fs::path path = dir_ / name;
        URDFWriter writer(path);
        writer.open();
        model.write(writer, false);
        return path;
    }

    static std::string text_of(const fs::path &path)
    {
        std::ostringstream text;
        text << std::ifstream(path).rdbuf();
        return text.str();
    }

    fs::path dir_;
};

bool contains(const std::string &text, const std::string &part)
{
    return text.find(part) != std::string::npos;
}

std::string robot(const std::string &content)
{
    return "<robot name=\"r\">" + content + "</robot>";
}

std::string joint(const std::string &name, const std::string &parent, const std::string &child,
                  const std::string &type = "fixed", const std::string &content = "")
{
    return "<joint name=\"" + name + "\" type=\"" + type + "\"><parent link=\"" + parent +
           "\"/><child link=\"" + child + "\"/>" + content + "</joint>";
}

const std::string A = "<link name=\"a\"/>";
const std::string B = "<link name=\"b\"/>";
const std::string C = "<link name=\"c\"/>";

// Has every element that a URDFModel holds, and numbers that need all their digits
URDFModel full_model()
{
    rb::Link base("base");
    base.inertial = rb::Inertial{{{0.1, -0.2, 1.0 / 3.0}, {0.1, 0.2, 0.3}}, 1.1};
    base.inertial->inertia << 3.0, 0.1, 0.2, //
        0.1, 4.0, 0.3,                       //
        0.2, 0.3, 5.0e-7;
    rb::VisualShape box{
        geometry::Box({0.1, 0.2, 0.3}), {}, rb::Material{"red"}, "shell & \"cover\" <1>"};
    rb::VisualShape mesh{geometry::MeshFile("package://robot/a.stl", {1.0, -1.0, 0.001})};
    mesh.material = rb::Material{"photo", RealColVec4d(0.1, 0.2, 0.3, 0.4), "photo.png"};
    base.visuals = {box, mesh};
    base.collisions = {{geometry::Sphere(0.25), geometry::Origin({1.0, 2.0, 3.0}), "ball"},
                       {geometry::Cylinder(0.1, 0.7), {}, ""}};

    rb::Joint slide("slide", rb::JointType::PRISMATIC, "base", "arm");
    slide.origin = {{0.0, 0.0, 0.7}, {0.0, bitsim::consts::maths::PI, 0.0}};
    slide.axis = {0.0, 0.6, 0.8};
    slide.limit = rb::JointLimit{-0.5, 0.75, 20.0, 1.5};
    slide.dynamics = rb::JointDynamics{0.01, 0.02};
    rb::Joint turn("turn", rb::JointType::CONTINUOUS, "base", "wheel");
    turn.mimic = rb::JointMimic{"slide", -2.0, 0.1};

    URDFModel model("full");
    model.add_material({"red", RealColVec4d(1.0, 0.0, 0.0, 1.0)});
    model.add_link(base).add_link(rb::Link("arm")).add_link(rb::Link("wheel"));
    model.add_joint(slide).add_joint(turn);
    return model;
}

// ---------------------------------------------------------------------------
// Reading
// ---------------------------------------------------------------------------

TEST_F(URDFFiles, TheLegOfTheLibrary)
{
    const URDFModel leg = read(bitsim::consts::ROBOTS_DIR + "/bitsim_leg.urdf");

    EXPECT_EQ(leg.name(), "bitsim_leg");
    EXPECT_EQ(leg.links().size(), 4u);
    EXPECT_EQ(leg.joints().size(), 3u);
    EXPECT_EQ(leg.root().name, "pelvis");
    EXPECT_DOUBLE_EQ(leg.mass(), 5.0 + 3.0 + 2.0 + 0.5);

    const rb::Joint &knee = leg.joint("knee");
    EXPECT_EQ(knee.type, rb::JointType::REVOLUTE);
    EXPECT_EQ(knee.parent, "thigh");
    EXPECT_EQ(knee.child, "shank");
    EXPECT_EQ(knee.origin.xyz, RealColVec3d(0.0, 0.0, -0.4));
    EXPECT_EQ(knee.axis, RealColVec3d(0.0, 1.0, 0.0));
    ASSERT_TRUE(knee.limit.has_value());
    EXPECT_DOUBLE_EQ(knee.limit->upper, 2.3);
    EXPECT_DOUBLE_EQ(knee.dynamics->friction, 0.05);

    const rb::Link &thigh = leg.link("thigh");
    // A cylinder of mass m, radius r and length l: m (3 r^2 + l^2) / 12 across its axis, and
    // m r^2 / 2 about it. 3 (3 x 0.0025 + 0.16) / 12 = 0.041875; 3 x 0.0025 / 2 = 0.00375
    EXPECT_DOUBLE_EQ(thigh.inertial->inertia(0, 0), 0.041875);
    EXPECT_DOUBLE_EQ(thigh.inertial->inertia(2, 2), 0.00375);
    EXPECT_DOUBLE_EQ(thigh.inertial->inertia(0, 1), 0.0);
    ASSERT_EQ(thigh.visuals.size(), 1u);
    EXPECT_DOUBLE_EQ(std::get<geometry::Cylinder>(thigh.visuals[0].geometry).length(), 0.4);
    EXPECT_EQ(thigh.visuals[0].material->name, "light");
}

TEST_F(URDFFiles, WhatIsLeftOutHasTheDefaultsOfTheFormat)
{
    const URDFModel model = read_text(robot(A + B + joint("j", "a", "b", "continuous")));
    const rb::Joint &j = model.joint("j");
    EXPECT_EQ(j.axis, RealColVec3d(1.0, 0.0, 0.0));
    EXPECT_EQ(j.origin.xyz, RealColVec3d(0.0, 0.0, 0.0));
    EXPECT_FALSE(j.limit.has_value());
    EXPECT_FALSE(j.dynamics.has_value());
    EXPECT_FALSE(model.link("a").inertial.has_value());
}

TEST_F(URDFFiles, AnglesTurnAboutTheFixedAxes)
{
    // Roll 90 degrees takes y to z, and then yaw 90 degrees leaves z where it is. In the other
    // order, y would go to -x and stay there
    const real_t quarter = bitsim::consts::maths::PI / 2.0;
    const geometry::Origin origin{{1.0, 2.0, 3.0}, {quarter, 0.0, quarter}};
    const RealColVec3d y = geometry::to_pose(origin).to_parent({0.0, 1.0, 0.0});
    EXPECT_NEAR(y.x(), 1.0, 1e-12);
    EXPECT_NEAR(y.y(), 2.0, 1e-12);
    EXPECT_NEAR(y.z(), 4.0, 1e-12);
}

TEST_F(URDFFiles, UnknownElementsAreListed)
{
    URDFReader reader(write_text(
        robot(A + B + joint("j", "a", "b", "fixed", "<safety_controller k_velocity=\"1\"/>") +
              "<gazebo/><!-- a comment --><transmission name=\"t\"/>")));
    reader.open();
    EXPECT_EQ(URDFModel::read(reader).ignored(),
              (std::vector<std::string>{"gazebo", "transmission", "joint 'j': safety_controller"}));
}

TEST_F(URDFFiles, NumbersWithASignOrManyBlanks)
{
    const URDFModel model = read_text(
        robot(A + B + joint("j", "a", "b", "fixed", "<origin xyz=\" +1.5  -2e-3\n 0.5 \"/>")));
    EXPECT_EQ(model.joint("j").origin.xyz, RealColVec3d(1.5, -2e-3, 0.5));
}

TEST_F(URDFFiles, WhatFilesOfRealRobotsHave)
{
    const URDFModel model =
        read_text(robot(A +
                        "<link name=\"b\"><collision><geometry><sphere radius=\"0\"/>"
                        "</geometry></collision></link>" +
                        joint("j", "a", "b", "fixed", "<axis xyz=\"0 0 0\"/>")));
    EXPECT_EQ(std::get<geometry::Sphere>(model.link("b").collisions[0].geometry).radius(), 0.0);
}

TEST_F(URDFFiles, AReaderMustBeOpen)
{
    URDFReader absent(dir_ / "absent.urdf");
    EXPECT_THROW(absent.open(), std::runtime_error);
    EXPECT_THROW(absent.read(), std::logic_error);
    JSONFileReader json(dir_ / "absent.json");
    EXPECT_THROW(json.open(), std::runtime_error);
}

TEST_F(URDFFiles, AReaderCanReadAgain)
{
    URDFReader reader(write_text(robot(A)));
    reader.open();
    EXPECT_EQ(URDFModel::read(reader).root().name, "a");
    EXPECT_EQ(URDFModel::read(reader).root().name, "a");
}

TEST_F(URDFFiles, AReaderDoesNotCheckTheTree)
{
    URDFReader reader(write_text(robot(A + B)));
    reader.open();
    EXPECT_EQ(reader.read().links.size(), 2u);
    EXPECT_THROW(URDFModel::read(reader), std::invalid_argument);
}

TEST(Shapes, Volumes)
{
    EXPECT_DOUBLE_EQ(geometry::Box({2.0, 3.0, 4.0}).volume(), 24.0);
    // pi r^2 l and 4/3 pi r^3
    EXPECT_DOUBLE_EQ(geometry::Cylinder(2.0, 3.0).volume(), 12.0 * bitsim::consts::maths::PI);
    EXPECT_DOUBLE_EQ(geometry::Sphere(3.0).volume(), 36.0 * bitsim::consts::maths::PI);
}

// ---------------------------------------------------------------------------
// What is refused
// ---------------------------------------------------------------------------

TEST_F(URDFFiles, BrokenXMLGivesTheFileAndTheLine)
{
    const std::string error = error_of("<robot name=\"r\">\n<link name=\"a\">\n</robot>");
    EXPECT_TRUE(contains(error, "robot.urdf")) << error;
    EXPECT_TRUE(contains(error, "line 3")) << error;
}

TEST_F(URDFFiles, ErrorsNameWhatIsWrong)
{
    const auto link = [](const std::string &content)
    { return robot("<link name=\"a\">" + content + "</link>"); };
    const auto shape = [&link](const std::string &content)
    { return link("<visual><geometry>" + content + "</geometry></visual>"); };
    const std::string inertia = "<inertia ixx=\"1\" iyy=\"1\" izz=\"1\"/>";

    const std::vector<std::pair<std::string, std::string>> cases{
        {"<sdf/>", "<robot> is missing"},
        {"<robot/>", "attribute name is missing"},
        {robot(""), "no links"},
        {robot("<xacro:macro name=\"m\"/>" + A), "xacro"},
        {robot(A + A), "two of the name 'a'"},
        {shape("<cone/>"), "no shape 'cone'"},
        {shape(""), "has no shape"},
        {link("<visual/>"), "<geometry> is missing"},
        {shape("<box size=\"1 2\"/>"), "must have 3 numbers"},
        {shape("<box size=\"1 2 3 4\"/>"), "must have 3 numbers"},
        {shape("<box size=\"1 2 x\"/>"), "not a number"},
        {shape("<box size=\"1 2 3mm\"/>"), "not a number"},
        {shape("<box size=\"1 2 nan\"/>"), "not a number"},
        {shape("<box size=\"1 2 0\"/>"), "Box: the sides"},
        {shape("<sphere radius=\"-1\"/>"), "Sphere: the radius"},
        {shape("<cylinder radius=\"1\" length=\"0\"/>"), "Cylinder: the radius"},
        {shape("<mesh filename=\"\"/>"), "must have a name"},
        {shape("<mesh filename=\"a\" scale=\"1 0 1\"/>"), "MeshFile: the scale"},
        {link("<inertial>" + inertia + "</inertial>"), "<mass> is missing"},
        {link("<inertial><mass value=\"-1\"/>" + inertia + "</inertial>"), "mass"},
        {link("<inertial><mass value=\"1\"/><inertia ixx=\"-1\" iyy=\"1\" izz=\"1\"/></inertial>"),
         "moments of inertia"},
        {robot("<material name=\"m\"><color rgba=\"0 0 2 1\"/></material>" + A), "color"},
        {robot(A + B + joint("j", "a", "b", "hinge")), "no joint type 'hinge'"},
        {robot(A + B + joint("j", "a", "b", "revolute")), "must have a limit"},
        {robot(A + B +
               joint("j", "a", "b", "prismatic",
                     "<limit lower=\"2\" upper=\"1\" effort=\"1\" velocity=\"1\"/>")),
         "lower limit"},
        {robot(A + B + joint("j", "a", "b", "revolute", "<limit effort=\"-1\" velocity=\"1\"/>")),
         "limits of effort"},
        {robot(A + B + joint("j", "a", "b", "continuous", "<axis xyz=\"0 0 0\"/>")), "axis"},
        {robot(A + B + joint("j", "a", "b", "fixed", "<dynamics damping=\"-1\"/>")), "damping"},
        {robot(A + B + joint("j", "a", "b", "fixed", "<mimic joint=\"k\"/>")), "mimics"},
    };
    for (const auto &[text, expected] : cases)
    {
        const std::string error = error_of(text);
        EXPECT_TRUE(contains(error, expected)) << text << "\ngave: " << error;
    }
    EXPECT_TRUE(contains(error_of(robot(A + B + joint("knee", "a", "b", "hinge"))), "knee"));
}

TEST_F(URDFFiles, TheLinksAndJointsMustMakeOneTree)
{
    EXPECT_TRUE(contains(error_of(robot(A + joint("j", "a", "z"))), "'z', which is not there"));
    EXPECT_TRUE(contains(error_of(robot(A + B)), "both roots"));
    EXPECT_TRUE(contains(error_of(robot(A + B + C + joint("j", "a", "c") + joint("k", "b", "c"))),
                         "child of two joints"));
    // a alone is a root, and b and c hold each other
    EXPECT_TRUE(
        contains(error_of(robot(A + B + C + joint("j", "b", "c") + joint("k", "c", "b"))), "loop"));
    EXPECT_TRUE(contains(error_of(robot(A + joint("j", "a", "a"))), "loop"));
    // The order in the file does not matter
    EXPECT_EQ(error_of(robot(joint("k", "b", "c") + C + joint("j", "a", "b") + B + A)), "");
}

// ---------------------------------------------------------------------------
// The model
// ---------------------------------------------------------------------------

TEST_F(URDFFiles, AModelFindsAndReplacesByName)
{
    URDFModel model = full_model();
    EXPECT_EQ(model.child_joints("base").size(), 2u);
    EXPECT_TRUE(model.child_joints("arm").empty());

    rb::Link arm = model.link("arm");
    arm.inertial = rb::Inertial{{}, 2.0, bitsim::RealMat3d::Identity()};
    model.replace_link(arm);
    EXPECT_DOUBLE_EQ(model.mass(), 1.1 + 2.0);

    arm.inertial->inertia(0, 1) = 0.5; // and not (1, 0)
    EXPECT_THROW(model.replace_link(arm), std::invalid_argument);
    EXPECT_DOUBLE_EQ(model.link("arm").inertial->inertia(0, 1), 0.0);

    rb::Joint slide = model.joint("slide");
    slide.limit.reset();
    EXPECT_THROW(model.replace_joint(slide), std::invalid_argument);

    EXPECT_THROW(model.link("absent"), std::out_of_range);
    EXPECT_THROW(model.joint("absent"), std::out_of_range);
    EXPECT_THROW(model.replace_link(rb::Link("absent")), std::out_of_range);
    EXPECT_THROW(URDFModel(""), std::invalid_argument);
}

// ---------------------------------------------------------------------------
// Writing
// ---------------------------------------------------------------------------

TEST_F(URDFFiles, WhatIsWrittenIsReadBackTheSame)
{
    const URDFModel model = full_model();
    const fs::path first = write(model, "first.urdf");
    const URDFModel copy = read(first);

    // Equal numbers, not near ones
    const rb::Inertial &inertial = *copy.link("base").inertial;
    EXPECT_EQ(inertial.origin.xyz.z(), 1.0 / 3.0);
    EXPECT_EQ(inertial.mass, 1.1);
    EXPECT_EQ(inertial.inertia, model.link("base").inertial->inertia);
    EXPECT_EQ(copy.joint("slide").origin.rpy.y(), bitsim::consts::maths::PI);
    EXPECT_EQ(copy.joint("slide").axis, RealColVec3d(0.0, 0.6, 0.8));
    EXPECT_EQ(copy.joint("slide").limit->upper, 0.75);
    EXPECT_EQ(copy.joint("slide").dynamics->friction, 0.02);
    EXPECT_EQ(copy.joint("turn").mimic->joint, "slide");
    EXPECT_EQ(copy.joint("turn").mimic->multiplier, -2.0);

    const auto &visuals = copy.link("base").visuals;
    ASSERT_EQ(visuals.size(), 2u);
    EXPECT_EQ(visuals[0].name, "shell & \"cover\" <1>");
    EXPECT_FALSE(visuals[0].material->color.has_value());
    EXPECT_EQ(std::get<geometry::MeshFile>(visuals[1].geometry).scale(),
              RealColVec3d(1.0, -1.0, 0.001));
    EXPECT_EQ(visuals[1].material->texture, "photo.png");
    const auto &collisions = copy.link("base").collisions;
    ASSERT_EQ(collisions.size(), 2u);
    EXPECT_EQ(std::get<geometry::Sphere>(collisions[0].geometry).radius(), 0.25);
    EXPECT_EQ(collisions[0].origin.xyz, RealColVec3d(1.0, 2.0, 3.0));
    EXPECT_EQ(collisions[0].origin.rpy, RealColVec3d(0.0, 0.0, 0.0));
    EXPECT_EQ(collisions[1].name, "");

    // And everything else: the copy gives the same file
    EXPECT_EQ(text_of(write(copy, "second.urdf")), text_of(first));
}

TEST_F(URDFFiles, TheHeaderIsACommentAfterTheDeclaration)
{
    const fs::path path = dir_ / "robot.urdf";
    URDFWriter writer(path);
    writer.open();
    full_model().write(writer);
    writer.close();
    EXPECT_TRUE(text_of(path).starts_with("<?xml version=\"1.0\" encoding=\"utf-8\"?>\n"
                                          "<!-- File Generated by bitsim at: "));
    EXPECT_EQ(read(path).name(), "full");
}

TEST_F(URDFFiles, AWriterMustBeOpenAndWritesOneRobot)
{
    URDFWriter writer(dir_ / "robot.urdf");
    EXPECT_THROW(full_model().write(writer), std::logic_error);
    writer.open();
    full_model().write(writer);
    EXPECT_THROW(full_model().write(writer), std::logic_error);
    writer.close();
    writer.open();
    EXPECT_NO_THROW(full_model().write(writer));
}

TEST_F(URDFFiles, AModelThatIsNoTreeIsNotWritten)
{
    URDFModel model = full_model();
    model.add_link(rb::Link("loose"));
    URDFWriter writer(dir_ / "robot.urdf");
    writer.open();
    EXPECT_THROW(model.write(writer), std::invalid_argument);
}

// ---------------------------------------------------------------------------
// FileWriterBase::open(), through the CSV writer
// ---------------------------------------------------------------------------

TEST_F(URDFFiles, AWriterAcceptsDotsInThePath)
{
    fs::create_directories(dir_ / "sub");
    CSVWriter given((dir_ / "sub" / ".." / "run.1.csv").string());
    given.open();
    EXPECT_TRUE(fs::exists(dir_ / "run.1.csv"));

    CSVWriter added((dir_ / "values").string());
    added.open();
    EXPECT_TRUE(fs::exists(dir_ / "values.csv"));
}

TEST_F(URDFFiles, AWriterRefusesAnotherSuffixAndAMissingDirectory)
{
    CSVWriter suffix((dir_ / "values.txt").string());
    EXPECT_THROW(suffix.open(), std::logic_error);
    CSVWriter directory((dir_ / "absent" / "values.csv").string());
    EXPECT_THROW(directory.open(), std::runtime_error);
}

} // namespace
