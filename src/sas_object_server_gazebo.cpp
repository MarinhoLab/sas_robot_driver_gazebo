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
 * @file sas_object_server_gazebo.cpp
 * @brief Gazebo object server implementation.
 *
 * Implements the ObjectServerGazebo class.
 */

#include "sas_object_server_gazebo.hpp"

namespace sas
{

std::weak_ptr<ObjectServerGazebo::PoseSubscriber> ObjectServerGazebo::shared_pose_subscriber_;

ObjectServerGazebo::PoseSubscriber::PoseSubscriber(const std::string& topic)
{
    const std::function<void(const gz::msgs::Pose_V&)> callback = [poses = poses_](const gz::msgs::Pose_V& msg)
    {
        const std::scoped_lock lock(poses->mutex);
        poses->msg = msg;
    };
    gazebo_node_.Subscribe(topic, callback);
}

gz::msgs::Pose_V ObjectServerGazebo::PoseSubscriber::get_poses() const
{
    const std::scoped_lock lock(poses_->mutex);
    return poses_->msg;
}

void ObjectServerGazebo::_set_pose_service_response_callback(const gz::msgs::Boolean&, const bool)
{
    //TODO if needed add something here
}

ObjectServerGazebo::ObjectServerGazebo(const std::shared_ptr<ObjectServer>& object_server,
                                       // NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
                                       std::string gazebo_entity_name, std::string gazebo_set_pose_service_name,
                                       const std::string& gazebo_world_dynamic_pose_topic)
    : sas::Object("sas::ObjectServerGazebo"),
      object_server_(object_server),
      gazebo_entity_name_(std::move(gazebo_entity_name)),
      gazebo_set_pose_service_name_(std::move(gazebo_set_pose_service_name))
{
    pose_to_gazebo_msg_.set_name(gazebo_entity_name_);
    pose_subscriber_ = shared_pose_subscriber_.lock();
    if (!pose_subscriber_)
    {
        pose_subscriber_ = std::make_shared<PoseSubscriber>(gazebo_world_dynamic_pose_topic);
        shared_pose_subscriber_ = pose_subscriber_;
    }
}

void ObjectServerGazebo::update()
{
    if (object_server_->is_enabled())
    {
        //Send target pose to Gazebo
        auto target_pose{object_server_->get_target_pose()};
        if (target_pose != last_pose_to_gazebo_)
        {
            auto r{target_pose.rotation()};
            auto t{target_pose.translation()};

            pose_to_gazebo_msg_.mutable_position()->set_x(t.q[1]);
            pose_to_gazebo_msg_.mutable_position()->set_y(t.q[2]);
            pose_to_gazebo_msg_.mutable_position()->set_z(t.q[3]);

            pose_to_gazebo_msg_.mutable_orientation()->set_w(r.q[0]);
            pose_to_gazebo_msg_.mutable_orientation()->set_x(r.q[1]);
            pose_to_gazebo_msg_.mutable_orientation()->set_y(r.q[2]);
            pose_to_gazebo_msg_.mutable_orientation()->set_z(r.q[3]);

            gazebo_node_.Request(gazebo_set_pose_service_name_, pose_to_gazebo_msg_,
                                 &ObjectServerGazebo::_set_pose_service_response_callback, this);

            last_pose_to_gazebo_ = target_pose;
        }
    }
    //Get current pose from Gazebo
    const auto poses_from_gazebo = pose_subscriber_->get_poses();
    for (auto i = 0; i < poses_from_gazebo.pose_size(); i++)
    {
        const auto& pose = poses_from_gazebo.pose(i);
        if (pose.name() == gazebo_entity_name_)
        {
            auto pose_r =
                DQ(pose.orientation().w(), pose.orientation().x(), pose.orientation().y(), pose.orientation().z());
            auto pose_t = DQ(0.0, pose.position().x(), pose.position().y(), pose.position().z());
            auto dq = (pose_r + 0.5 * E_ * pose_t * pose_r).normalize();
            object_server_->send_pose(dq);
        }
    }
}

}  // namespace sas