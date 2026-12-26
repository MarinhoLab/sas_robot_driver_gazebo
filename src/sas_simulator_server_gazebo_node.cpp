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
#
# ################################################################
#
#   Author: Murilo M. Marinho, email: murilomarinho@ieee.org
#
# ################################################################
# Contributors:
#   ---
*/

/**
 * @file sas_simulator_server_gazebo_node.cpp
 * @brief Gazebo simulator server node.
 *
 * Exposes Gazebo simulation control through ROS and, optionally, moves the Gazebo GUI's
 * view to a configured pose once the GUI is up.
 */

#include <algorithm>
#include <chrono>
#include <memory>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <gz/msgs.hh>
#include <gz/transport.hh>
#include <rclcpp/rclcpp.hpp>
#include <sas_core/sas_clock.hpp>
#include <sas_core/sas_shutdown_signaler.hpp>
#include <sas_common/sas_common.hpp>
#include <sas_common/sas_simulator_server.hpp>

/*********************************************
 * SIGNAL HANDLER
 * *******************************************/
#include <csignal>
// The signal handler can only reach a global variable.
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
static sas::ShutdownSignaler ss;
void sig_int_handler(int)
{
    ss.shutdown();
}

/**
 * @brief Receive Gazebo world control responses.
 */
void world_control_callback(const gz::msgs::Boolean&, const bool)
{
    //TODO add something here if needed
}

/**
 * @brief Request simulation start.
 *
 * Sends a Gazebo world control request with pause disabled.
 *
 * @param node Gazebo transport node used for the request.
 * @param service_name Gazebo world control service name.
 */
void start_simulation_callback(gz::transport::Node& node, const std::string& service_name)
{
    gz::msgs::WorldControl msg;
    msg.set_pause(false);
    node.Request(service_name, msg, &world_control_callback);
}

/**
 * @brief Request simulation stop.
 *
 * Sends a Gazebo world control request with pause enabled.
 *
 * @param node Gazebo transport node used for the request.
 * @param service_name Gazebo world control service name.
 */
void stop_simulation_callback(gz::transport::Node& node, const std::string& service_name)
{
    gz::msgs::WorldControl msg;
    msg.set_pause(true);
    node.Request(service_name, msg, &world_control_callback);
}

/**
 * @brief Move the Gazebo GUI's view to a fixed pose once the GUI is up.
 *
 * A world's `<camera_pose>` (MinimalScene) is applied only when the GUI exists before the world
 * loads; a GUI started together with the world, the usual `gz sim world.sdf`, opens on Gazebo's
 * default view instead. The GUI's CameraTracking plugin (in Gazebo's default GUI layout) offers
 * the `/gui/move_to/pose` service; this waits for it to appear and sends it the pose a few times,
 * since the service is advertised as the plugin loads, possibly before the scene's camera exists.
 * Nothing is sent, and nothing waits, without a GUI: headless runs are unaffected.
 */
class GuiCameraMover
{
public:
    /**
     * @param pose [x, y, z, roll, pitch, yaw] in the world frame (m, rad).
     * @param timeout_sec How long to wait for the GUI before giving up.
     */
    GuiCameraMover(const std::vector<double>& pose, double timeout_sec)
        : timeout_{std::chrono::duration<double>(timeout_sec)}, start_{std::chrono::steady_clock::now()}
    {
        if (pose.size() != 6)
            throw std::runtime_error("gui_camera_pose must have 6 values [x, y, z, roll, pitch, yaw], got " +
                                     std::to_string(pose.size()));
        const double cr = std::cos(pose[3] / 2);
        const double sr = std::sin(pose[3] / 2);
        const double cp = std::cos(pose[4] / 2);
        const double sp = std::sin(pose[4] / 2);
        const double cy = std::cos(pose[5] / 2);
        const double sy = std::sin(pose[5] / 2);
        auto* p = request_.mutable_pose();
        p->mutable_position()->set_x(pose[0]);
        p->mutable_position()->set_y(pose[1]);
        p->mutable_position()->set_z(pose[2]);
        p->mutable_orientation()->set_w(cr * cp * cy + sr * sp * sy);
        p->mutable_orientation()->set_x(sr * cp * cy - cr * sp * sy);
        p->mutable_orientation()->set_y(cr * sp * cy + sr * cp * sy);
        p->mutable_orientation()->set_z(cr * cp * sy - sr * sp * cy);
    }

    /**
     * @brief Call from the node's loop: does at most one check or request per second.
     * @return false once it is done (the view was moved, or the GUI never appeared).
     */
    bool update(gz::transport::Node& node, const rclcpp::Logger& logger)
    {
        const auto now = std::chrono::steady_clock::now();
        if (now - last_attempt_ < std::chrono::seconds(1))
            return true;
        last_attempt_ = now;
        if (requests_sent_ == 0)
        {
            std::vector<std::string> services;
            node.ServiceList(services);
            if (std::find(services.begin(), services.end(), kService) == services.end())
            {
                if (now - start_ > timeout_)
                {
                    RCLCPP_INFO_STREAM(logger, "No " << kService << " (no Gazebo GUI?): gui_camera_pose not applied.");
                    return false;
                }
                return true;
            }
        }
        node.Request(kService, request_, &GuiCameraMover::response_callback);
        if (++requests_sent_ < kRequests)
            return true;
        RCLCPP_INFO_STREAM(logger, "Moved the Gazebo GUI's view to gui_camera_pose.");
        return false;
    }

private:
    static void response_callback(const gz::msgs::Boolean&, const bool) {}

    static constexpr const char* kService = "/gui/move_to/pose";
    static constexpr int kRequests = 5;
    gz::msgs::GUICamera request_;
    std::chrono::duration<double> timeout_;
    std::chrono::steady_clock::time_point start_;
    std::chrono::steady_clock::time_point last_attempt_;
    int requests_sent_{0};
};

/**
 * @brief Run the Gazebo simulator server node.
 *
 * Reads ROS parameters, binds Gazebo control requests to a SimulatorServer,
 * and processes ROS callbacks until shutdown.
 */
int main(int argc, char** argv)
{
    if (signal(SIGINT, sig_int_handler) == SIG_ERR)
        throw std::runtime_error("::Error setting the signal int handler.");

    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    auto node = std::make_shared<rclcpp::Node>("sas_simulator_server_gazebo_node");

    try
    {
        gz::transport::Node gazebo_node;

        std::string service_name;  //Example: {"/world/shapes/control"};
        sas::get_ros_parameter(node, "service_name", service_name);
        double sampling_time = NAN;
        sas::get_ros_optional_parameter(node, "thread_sampling_time_sec", sampling_time, 0.01);
        bool autostart = false;
        sas::get_ros_optional_parameter(node, "autostart", autostart, true);
        std::vector<double> gui_camera_pose;
        sas::get_ros_optional_parameter(node, "gui_camera_pose", gui_camera_pose, std::vector<double>{});
        double gui_camera_timeout = NAN;
        sas::get_ros_optional_parameter(node, "gui_camera_timeout_sec", gui_camera_timeout, 60.0);
        std::unique_ptr<GuiCameraMover> gui_camera_mover;
        if (!gui_camera_pose.empty())
            gui_camera_mover = std::make_unique<GuiCameraMover>(gui_camera_pose, gui_camera_timeout);

        sas::Clock clock{sampling_time};

        auto simulator_server = sas::SimulatorServer(node);
        auto f1 = [&gazebo_node, &service_name]() { start_simulation_callback(gazebo_node, service_name); };
        auto f2 = [&gazebo_node, &service_name]() { stop_simulation_callback(gazebo_node, service_name); };
        simulator_server.set_start_simulation_callback(f1);
        simulator_server.set_stop_simulation_callback(f2);

        if (autostart)
        {
            RCLCPP_INFO(node->get_logger(), "Autostarting the simulation...");
            start_simulation_callback(gazebo_node, service_name);
        }

        clock.init();
        while (!ss.should_shutdown())
        {
            rclcpp::spin_some(node);
            if (gui_camera_mover && !gui_camera_mover->update(gazebo_node, node->get_logger()))
                gui_camera_mover.reset();
            clock.update_and_sleep();
        }

        //Statistics
        std::cout << "Statistics for the entire loop" << std::endl;
        std::cout << "  Mean computation time: "
                  << clock.get_statistics(sas::Statistics::Mean, sas::Clock::TimeType::Computational) << std::endl;
        std::cout << "  Mean idle time: " << clock.get_statistics(sas::Statistics::Mean, sas::Clock::TimeType::Idle)
                  << std::endl;
        std::cout << "  Mean effective thread sampling time: "
                  << clock.get_statistics(sas::Statistics::Mean, sas::Clock::TimeType::EffectiveSampling) << std::endl;
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR_STREAM_ONCE(node->get_logger(), std::string("::Exception::") + e.what());
    }

    return 0;
}