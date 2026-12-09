#include <memory>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/parameter_client.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <Eigen/Dense>
#include <geometry_msgs/msg/quaternion.hpp>
#include <cstdlib>
#include <stdexcept>

geometry_msgs::msg::Quaternion orientationFromZAxis(
    const Eigen::Vector3d& direction,
    const Eigen::Vector3d& up_hint = Eigen::Vector3d::UnitX())
{
        //scales z axis to unit vector which is basically the direction of the tool along a axis specified in orientation (0,0,0)
    Eigen::Vector3d z = direction.normalized();

    // Avoid a degenerate cross product if z is parallel to the hint
    Eigen::Vector3d up = up_hint;
    if (std::abs(z.dot(up)) > 0.99) {
        up = Eigen::Vector3d::UnitY();
    }
    //cross product of up and z to get x axis, then cross product of z and x to get y axis, then create rotation matrix
    Eigen::Vector3d x = up.cross(z).normalized();
    Eigen::Vector3d y = z.cross(x);

    Eigen::Matrix3d R;
    R.col(0) = x;
    R.col(1) = y;
    R.col(2) = z;

    Eigen::Quaterniond q(R);
    q.normalize();

    geometry_msgs::msg::Quaternion msg;
    msg.x = q.x();
    msg.y = q.y();
    msg.z = q.z();
    msg.w = q.w();
    return msg;
}

std::vector<std::vector<std::string>> readCSV(const std::string& filename) {
    std::vector<std::vector<std::string>> data;
    std::ifstream file(filename);
    
    if (!file.is_open()) {
        std::cerr << "Failed to open file: " << filename << std::endl;
        return data;
    }

    std::string line;
    while (std::getline(file, line)) {
        std::vector<std::string> row;
        std::stringstream ss(line);
        std::string cell;

        while (std::getline(ss, cell, ',')) {
            row.push_back(cell);
        }

        data.push_back(row);
    }

    file.close();
    return data;
}

int main(int argc, char* argv[])
{

    const char* home = std::getenv("HOME");
    if (home == nullptr) {
        std::cerr << "HOME environment variable is not set\n";
        return 1;
    }

    const std::string filename =
        std::string(home) +
        "/meca_project/meca_control_for_phantom_scans/"
        "src/cameralib/yolo_stuff/model_training_images/"
        "3d_point_datav1.csv";
    auto data = readCSV(filename);

    if (data.size() < 2 ||
        data[0].size() < 3 ||
        data[1].size() < 3) {
        std::cerr << "CSV must contain at least two rows with X,Y,Z values: "
                << filename << '\n';
        return 1;
    }

    double x;
    double y;
    double z;
    double x_next;
    double y_next;
    double z_next;
    std::size_t start_row = 3;

    if (data.size() < start_row + 2 ||
        data[start_row].size() < 3 ||
        data[start_row + 1].size() < 3) {
        std::cerr << "CSV must contain at least two numeric position rows: "
                << filename << '\n';
        return 1;
    }

    try {
        x = std::stod(data[start_row][0]);
        y = std::stod(data[start_row][1]);
        z = std::stod(data[start_row][2]);
        /*x = 0.0272308;
        y = 0.188042;
        z = 0.307947;
        /*x_next = std::stod(data[start_row + 1][0]);
        y_next = std::stod(data[start_row + 1][1]);
        z_next = std::stod(data[start_row + 1][2]);*/
    } catch (const std::invalid_argument&) {
        std::cerr << "CSV contains an invalid numeric position\n";
        return 1;
    } catch (const std::out_of_range&) {
        std::cerr << "CSV contains a numeric position outside the supported range\n";
        return 1;
    }
    Eigen::Vector3d dir(0.0, 1.0, 0.0);   // intended tool Z direction
    auto orientation = orientationFromZAxis(dir, -Eigen::Vector3d::UnitX());

    // 1. Initialize ROS 2 and create the node
    rclcpp::init(argc, argv);
    auto const node = std::make_shared<rclcpp::Node>(
            "meca_pose_goal_node",
            rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
    auto const logger = rclcpp::get_logger("meca_pose_goal_node");

    rclcpp::SyncParametersClient move_group_params(node, "/move_group");
    if (!move_group_params.wait_for_service(std::chrono::seconds(10)))
        {
            RCLCPP_FATAL(logger, "MoveIt move_group parameter service is unavailable");
            rclcpp::shutdown();
            return 1;
        }

    std::vector<std::string> model_parameters{
            "robot_description",
            "robot_description_semantic",
        };

    auto const kinematics_parameters =
        move_group_params.list_parameters({"robot_description_kinematics"}, 10).names;
    if (kinematics_parameters.empty())
    {
        RCLCPP_FATAL(logger, "Missing MoveIt parameters under robot_description_kinematics");
        rclcpp::shutdown();
        return 1;
    }
    model_parameters.insert(
        model_parameters.end(), kinematics_parameters.begin(), kinematics_parameters.end());

    
    auto parameters = move_group_params.get_parameters(model_parameters);
    for (auto & parameter : parameters)
    {
        if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET)
        {
            RCLCPP_FATAL(logger, "Missing MoveIt parameter: %s", parameter.get_name().c_str());
            rclcpp::shutdown();
            return 1;
        }
        if (!node->has_parameter(parameter.get_name()))
        {
            node->declare_parameter(parameter.get_name(), parameter.get_parameter_value());
        }
    }

    // 2. Create the MoveGroupInterface for your robot's planning group
    using moveit::planning_interface::MoveGroupInterface;
    moveit::planning_interface::MoveGroupInterface arm(node, "meca_arm");
    arm.setPoseReferenceFrame("base_link");
    arm.setEndEffectorLink("link_6");
    printf("Planning frame: %s\n", arm.getPlanningFrame().c_str());
    printf("x co ordinate: %f\n", x);
    printf("y co ordinate: %f\n", y);
    printf("z co ordinate: %f\n", z);
    printf("Orientation: x=%f, y=%f, z=%f, w=%f\n", orientation.x, orientation.y, orientation.z, orientation.w);
    // 3. Define the target X, Y, Z position and orientation
    geometry_msgs::msg::Pose target_pose;
    target_pose.position.x = x;
    target_pose.position.y = y;
    target_pose.position.z = z;
    target_pose.orientation.x = orientation.x;
    target_pose.orientation.y = orientation.y;
    target_pose.orientation.z = orientation.z;
    target_pose.orientation.w = orientation.w;
    arm.setPoseTarget(target_pose);

    // 4. Plan the motion
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    bool const success = static_cast<bool>(arm.plan(plan));

    // 5. Execute the plan if valid
    if (success)
    {
        arm.execute(plan);
        RCLCPP_INFO(logger, "Motion executed successfully.");
    }
    else
    {
        RCLCPP_ERROR(logger, "Planning failed!");
    }

    // 6. Shutdown ROS 2
    rclcpp::shutdown();
    return 0;
}


