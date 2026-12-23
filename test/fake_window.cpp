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
 * @file fake_window.cpp
 * @brief The service of Gazebo's window that moves its view, for test_simulation.py. Prints the poses that it gets.
 */

#include <functional>
#include <iostream>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/gui_camera.pb.h>
#include <gz/transport/Node.hh>

int main()
{
    const std::function<bool(const gz::msgs::GUICamera&, gz::msgs::Boolean&)> move_to_pose =
        [](const gz::msgs::GUICamera& request, gz::msgs::Boolean& response)
    {
        const auto& position = request.pose().position();
        const auto& orientation = request.pose().orientation();
        std::cout.precision(15);
        std::cout << position.x() << " " << position.y() << " " << position.z() << " " << orientation.w() << " "
                  << orientation.x() << " " << orientation.y() << " " << orientation.z() << std::endl;
        response.set_data(true);
        return true;
    };
    gz::transport::Node node;
    if (!node.Advertise("/gui/move_to/pose", move_to_pose))
        return 1;
    gz::transport::waitForShutdown();
    return 0;
}
