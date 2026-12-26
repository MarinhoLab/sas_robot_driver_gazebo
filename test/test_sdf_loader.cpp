/*
# Copyright (c) 2026 Murilo Marques Marinho
#
#    This file is part of sas_robot_driver_gazebo.
#
#    sas_robot_driver_gazebo is free software: you can redistribute it and/or modify
#    it under the terms of the GNU Lesser General Public License as published by
#    the Free Software Foundation, either version 2.1 of the License, or
#    (at your option) any later version.
#
#    sas_robot_driver_gazebo is distributed in the hope that it will be useful,
#    but WITHOUT ANY WARRANTY; without even the implied warranty of
#    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#    GNU Lesser General Public License for more details.
#
#    You should have received a copy of the GNU Lesser General Public License
#    along with sas_robot_driver_gazebo.  If not, see <https://www.gnu.org/licenses/>.
*/

/**
 * @file test_sdf_loader.cpp
 * @brief Tests of SdfSerialManipulatorLoader with small SDF files that are written here.
 *
 * test_sdf_serial_manipulator_loader checks the robots of this package.
 */

#include <filesystem>
#include <fstream>
#include <string>

#include <gtest/gtest.h>
#include <unistd.h>

#include <sas_robot_driver_gazebo/SdfSerialManipulatorLoader.h>

using sas_robot_driver_gazebo::SdfManipulatorResult;
using sas_robot_driver_gazebo::SdfSerialManipulatorLoader;

namespace
{

/// A folder for the files of one test, which is also the current one during the test.
class SdfLoader : public testing::Test
{
protected:
    void SetUp() override
    {
        std::string folder = testing::TempDir() + "sdf_loader_XXXXXX";
        ASSERT_NE(mkdtemp(folder.data()), nullptr);
        folder_ = folder;
        previous_folder_ = std::filesystem::current_path();
        std::filesystem::current_path(folder_);
    }

    void TearDown() override
    {
        std::filesystem::current_path(previous_folder_);
        std::filesystem::remove_all(folder_);
    }

    static void write(const std::string& name, const std::string& content)
    {
        std::ofstream(name) << "<?xml version='1.0'?><sdf version='1.11'>" << content << "</sdf>";
    }

    /// Load a robot whose joints and links are given.
    static SdfManipulatorResult load(const std::string& joints_and_links)
    {
        write("robot.sdf", "<model name='robot'><link name='base'/>" + joints_and_links + "</model>");
        return SdfSerialManipulatorLoader().LoadFromFile("robot.sdf");
    }

    /// The message of the exception that loading the robot throws.
    static std::string error_of(const std::string& joints_and_links)
    {
        try
        {
            load(joints_and_links);
        }
        catch (const std::runtime_error& e)
        {
            return e.what();
        }
        return "no exception";
    }

    std::filesystem::path folder_;
    std::filesystem::path previous_folder_;
};

std::string joint(const std::string& name, const std::string& parent, const std::string& child,
                  const std::string& pose = "", const std::string& type = "revolute",
                  const std::string& axis = "<xyz>0 0 1</xyz>")
{
    return "<joint name='" + name + "' type='" + type + "'>" + pose + "<parent>" + parent + "</parent><child>" + child +
           "</child><axis>" + axis + "</axis></joint>";
}

/// A robot with one joint.
std::string one_joint_model(const std::string& name, const std::string& joint_name)
{
    return "<model name='" + name + "'><link name='base'/><link name='tip'/>" + joint(joint_name, "base", "tip") +
           "</model>";
}

}  // namespace

/// SDF's defaults are poses of links in the frame of the model and of joints in the frame of their child link.
TEST_F(SdfLoader, PosesInTheDefaultFrames)
{
    const auto robot = load(
        "<link name='upper'><pose>0.1 0 0.5 0 0 0</pose></link>"
        "<link name='lower'><pose>0.1 0.2 1.5 1.5707963267948966 0 0</pose></link>" +
        joint("a", "base", "upper", "<pose>-0.1 0 0 0 0 0</pose>") + joint("b", "upper", "lower"));
    // The same robot, with each pose in the frame of what is before it in the chain.
    const auto relative = load(
        "<link name='upper'><pose relative_to='a'>0.1 0 0 0 0 0</pose></link>"
        "<link name='lower'><pose relative_to='b'/></link>" +
        joint("a", "base", "upper", "<pose relative_to='base'>0 0 0.5 0 0 0</pose>") +
        joint("b", "upper", "lower", "<pose relative_to='upper'>0 0.2 1 1.5707963267948966 0 0</pose>"));

    // At zero the last link is where the file says.
    const Eigen::Vector3d tip = robot.model.fkm(Eigen::Vector2d(0.0, 0.0)).translation().vec3();
    EXPECT_NEAR((tip - Eigen::Vector3d(0.1, 0.2, 1.5)).norm(), 0.0, 1e-12) << tip.transpose();
    // A quarter turn of the first joint, whose axis is the z axis of the base.
    const Eigen::Vector3d turned = robot.model.fkm(Eigen::Vector2d(M_PI_2, 0.0)).translation().vec3();
    EXPECT_NEAR((turned - Eigen::Vector3d(-0.2, 0.1, 1.5)).norm(), 0.0, 1e-12) << turned.transpose();

    for (const Eigen::Vector2d& q : {Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(0.4, -1.2), Eigen::Vector2d(-2.0, 0.7)})
        EXPECT_NEAR((robot.model.fkm(q).vec8() - relative.model.fkm(q).vec8()).norm(), 0.0, 1e-12) << q.transpose();
}

TEST_F(SdfLoader, NamesLimitsAndActuationInTheOrderOfTheChain)
{
    // The file has the second joint first.
    const auto robot = load("<link name='upper'/><link name='lower'/>" +
                            joint("b", "upper", "lower", "", "prismatic",
                                  "<xyz>0 0 1</xyz><limit><lower>-0.2</lower><upper>0.3</upper></limit>") +
                            joint("a", "base", "upper", "", "revolute",
                                  "<xyz>0 0 1</xyz><limit><lower>-1</lower><upper>2</upper></limit>"));
    EXPECT_EQ(robot.joint_names, (std::vector<std::string>{"a", "b"}));
    EXPECT_EQ(robot.link_names, (std::vector<std::string>{"upper", "lower"}));
    EXPECT_EQ(robot.actuation_type_names, (std::vector<std::string>{"RZ", "TZ"}));
    EXPECT_EQ(robot.lower_limits, Eigen::Vector2d(-1.0, -0.2));
    EXPECT_EQ(robot.upper_limits, Eigen::Vector2d(2.0, 0.3));
    EXPECT_NEAR(robot.model.fkm(Eigen::Vector2d(0.0, 0.25)).translation().vec3()(2), 0.25, 1e-12);
}

/// As in the README: `sdf2manipulator sdf/ur3e_world.sdf`.
TEST_F(SdfLoader, IncludesAreNextToTheFile)
{
    std::filesystem::create_directory("scenes");
    write("scenes/robot.sdf", one_joint_model("robot", "a"));
    write("scenes/world.sdf", "<world name='w'><include><uri>robot.sdf</uri></include></world>");
    for (const std::string& path : {std::string("scenes/world.sdf"), (folder_ / "scenes/world.sdf").string()})
    {
        const auto robot = SdfSerialManipulatorLoader().LoadFromFile(path);
        EXPECT_EQ(robot.source_scope, "robot") << path;
        EXPECT_EQ(robot.source_path, path);
    }
    std::filesystem::current_path("scenes");
    EXPECT_EQ(SdfSerialManipulatorLoader().LoadFromFile("world.sdf").source_scope, "robot");
}

TEST_F(SdfLoader, SelectsAModel)
{
    write("world.sdf", "<world name='w'>" + one_joint_model("a_robot_with_a_long_name", "a") + "<model name='x'>" +
                           one_joint_model("y", "b") + "</model></world>");
    const SdfSerialManipulatorLoader loader;
    EXPECT_EQ(loader.LoadFromFile("world.sdf").source_scope, "x::y");
    EXPECT_EQ(loader.LoadFromFile("world.sdf").joint_names, std::vector<std::string>{"b"});
    EXPECT_EQ(loader.LoadFromFile("world.sdf", "a_robot_with_a_long_name").joint_names, std::vector<std::string>{"a"});
    try
    {
        static_cast<void>(loader.LoadFromFile("world.sdf", "z"));
        FAIL() << "There is no model z.";
    }
    catch (const std::runtime_error& e)
    {
        EXPECT_NE(std::string(e.what()).find("[x::y]"), std::string::npos) << e.what();
    }
}

TEST_F(SdfLoader, RefusesWhatIsNotASerialManipulator)
{
    const std::string links = "<link name='upper'/><link name='lower'/>";
    const auto refused = [&](const std::string& joints, const std::string& reason)
    {
        const std::string error = error_of(links + joints);
        EXPECT_NE(error.find(reason), std::string::npos) << error;
    };
    refused(joint("a", "base", "upper") + joint("b", "base", "lower"), "'a' and 'b'");
    refused(joint("a", "base", "upper") + joint("b", "upper", "lower", "", "fixed"), "'b' has");
    refused(joint("a", "base", "upper", "", "revolute", "<xyz>0 1 0</xyz>"), "+z axis");
    refused(joint("a", "base", "upper", "", "revolute", "<xyz expressed_in='__model__'>0 0 1</xyz>"), "'__model__'");
    refused(joint("a", "upper", "lower"), "'base'");
    refused("", "No kinematic model");
    EXPECT_THROW(static_cast<void>(SdfSerialManipulatorLoader().LoadFromFile("not_there.sdf")), std::runtime_error);
    EXPECT_THROW(static_cast<void>(SdfSerialManipulatorLoader().LoadFromModel(nullptr)), std::runtime_error);
}
