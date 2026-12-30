#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <std_msgs/msg/empty.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

#include <chrono>
#include <memory>
#include <thread>
#include <vector>
#include <string>

using MoveGroup = moveit::planning_interface::MoveGroupInterface;
using PlanningScene = moveit::planning_interface::PlanningSceneInterface;
using Pose = geometry_msgs::msg::Pose;

double rCyl = 0.016;
double hCyl = 0.1;

double xTab = 0.0;
double yTab = 0.0;
double zTab = 0.399;
double wTab = 2.0;
double lTab = 2.0;
double hTab = 0.798;

bool planExecute(MoveGroup& group,
                 MoveGroup::Plan& plan,
                 const std::shared_ptr<rclcpp::Node>& node,
                 const std::string& stepName)
{
    auto planIndicator = group.plan(plan);
    if (planIndicator == moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_INFO(node->get_logger(), "Execute the step: %s", stepName.c_str());
        group.execute(plan);
        return true;
    }
    RCLCPP_ERROR(node->get_logger(), "Failed the step: %s", stepName.c_str());
    return false;
}

void attachCylinder(PlanningScene& planScene,
                    const std::string& ee_link,
                    const std::vector<std::string>& touch_links,
                    double x, double y, double z,
                    double rC, double hC,
                    const std::shared_ptr<rclcpp::Node>& node)
{
    moveit_msgs::msg::AttachedCollisionObject aco;
    aco.link_name = ee_link;
    aco.object.header.frame_id = "world";
    aco.object.id = "cylinder1";

    shape_msgs::msg::SolidPrimitive prim;
    prim.type = prim.CYLINDER;
    prim.dimensions = {hC, rC};

    Pose pose;
    pose.position.x = x;
    pose.position.y = y;
    pose.position.z = z;
    pose.orientation.w = 1.0;

    aco.object.primitives.push_back(prim);
    aco.object.primitive_poses.push_back(pose);
    aco.object.operation = aco.object.ADD;
    aco.touch_links = touch_links;

    planScene.applyAttachedCollisionObjects({aco});
    RCLCPP_INFO(node->get_logger(), "Cylinder attached as collision object!");
    rclcpp::sleep_for(std::chrono::milliseconds(500));
}

void detachCylinder(PlanningScene& psi,
                    const std::string& ee_link,
                    const std::shared_ptr<rclcpp::Node>& node)
{
    moveit_msgs::msg::AttachedCollisionObject aco;
    aco.link_name = ee_link;
    aco.object.id = "cylinder1";
    aco.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    psi.applyAttachedCollisionObjects({aco});

    psi.removeCollisionObjects({"cylinder1"});
    RCLCPP_INFO(node->get_logger(), "Cylinder detached and removed!");
    rclcpp::sleep_for(std::chrono::milliseconds(500));
}

void addCylinder(PlanningScene& planScene,
                 double x, double y, double z,
                 double rC, double hC)
{
    moveit_msgs::msg::CollisionObject cyl;
    cyl.header.frame_id = "world";
    cyl.id = "cylinder1";

    shape_msgs::msg::SolidPrimitive prim;
    prim.type = prim.CYLINDER;
    prim.dimensions = {hC, rC};

    Pose pose;
    pose.position.x = x;
    pose.position.y = y;
    pose.position.z = z;
    pose.orientation.w = 1.0;

    cyl.primitives.push_back(prim);
    cyl.primitive_poses.push_back(pose);
    cyl.operation = cyl.ADD;

    planScene.applyCollisionObjects({cyl});
    rclcpp::sleep_for(std::chrono::milliseconds(500));
}

void runExecutor(rclcpp::executors::SingleThreadedExecutor* executor)
{
    executor->spin();
}

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("control_node");
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spinner(runExecutor, &executor);

    auto gz_attach_pub = node->create_publisher<std_msgs::msg::Empty>("/cylinder/attach", 10);
    auto gz_detach_pub = node->create_publisher<std_msgs::msg::Empty>("/cylinder/detach", 10);

    node->declare_parameter<std::string>("ee_link", "end_effector_link");
    node->declare_parameter<std::vector<std::string>>("touch_links", {"end_effector_link"});
    node->declare_parameter<std::vector<double>>("upright_pose", {0.0, 0.25, 0.45, 0.35, 0.0});
    node->declare_parameter<std::vector<double>>("pick_above_joints", {-0.6512, 0.4133, 1.132, 0.2727, 0.0});
    node->declare_parameter<std::vector<double>>("pick_grasp_joints", {-0.6512, 0.7633, 1.132, 0.2727, 0.0});
    node->declare_parameter<std::vector<double>>("place_above_joints", {0.6512, 0.4133, 1.132, 0.2727, 0.0});
    node->declare_parameter<std::vector<double>>("place_grasp_joints", {0.6512, 0.7033, 1.132, 0.2727, 0.0});
    node->declare_parameter<std::vector<double>>("gripper_open", {0.55});
    node->declare_parameter<std::vector<double>>("gripper_close", {0.22});
    node->declare_parameter<std::vector<double>>("cyl_pose", {0.283, 0.195, 0.855});

    std::string ee_link      = node->get_parameter("ee_link").as_string();
    auto touch_links         = node->get_parameter("touch_links").as_string_array();
    auto upright_pose        = node->get_parameter("upright_pose").as_double_array();
    auto pick_above_joints   = node->get_parameter("pick_above_joints").as_double_array();
    auto pick_grasp_joints   = node->get_parameter("pick_grasp_joints").as_double_array();
    auto place_above_joints  = node->get_parameter("place_above_joints").as_double_array();
    auto place_grasp_joints  = node->get_parameter("place_grasp_joints").as_double_array();
    auto gripper_open        = node->get_parameter("gripper_open").as_double_array();
    auto gripper_close       = node->get_parameter("gripper_close").as_double_array();
    auto cyl_pose            = node->get_parameter("cyl_pose").as_double_array();

    double xCyl = cyl_pose[0], yCyl = cyl_pose[1], zCyl = cyl_pose[2];

    MoveGroup arm(node, "arm");
    MoveGroup gripper(node, "gripper");
    PlanningScene planning_scene;

    arm.setPlanningTime(15.0);
    arm.setMaxVelocityScalingFactor(0.2);
    arm.setMaxAccelerationScalingFactor(0.2);
    gripper.setGoalJointTolerance(0.005);

    MoveGroup::Plan plan;

    // Add table collision object
    moveit_msgs::msg::CollisionObject table;
    table.header.frame_id = "world";
    table.id = "table";
    shape_msgs::msg::SolidPrimitive tableBox;
    tableBox.type = tableBox.BOX;
    tableBox.dimensions = {wTab, lTab, hTab};

    Pose tablePose;
    tablePose.position.x = xTab;
    tablePose.position.y = yTab;
    tablePose.position.z = zTab;
    tablePose.orientation.w = 1.0;

    table.primitives.push_back(tableBox);
    table.primitive_poses.push_back(tablePose);
    table.operation = table.ADD;

    planning_scene.applyCollisionObjects({table});
    RCLCPP_INFO(node->get_logger(), "Table added as the collision object!");
    rclcpp::sleep_for(std::chrono::milliseconds(500));

    // (1) Home
    arm.setNamedTarget("home");
    if (!planExecute(arm, plan, node, "Home position.")) goto codeEnd;

    // (2) Open gripper
    gripper.setJointValueTarget(gripper_open);
    if (!planExecute(gripper, plan, node, "Open the gripper.")) goto codeEnd;
    rclcpp::sleep_for(std::chrono::milliseconds(500));

    // (3) Ready pose
    arm.setJointValueTarget(upright_pose);
    if (!planExecute(arm, plan, node, "Move to ready pose")) goto codeEnd;

    // (4) Above A
    arm.setJointValueTarget(pick_above_joints);
    if (!planExecute(arm, plan, node, "Move above A")) goto codeEnd;

    // (5) Descend to grasp A
    arm.setJointValueTarget(pick_grasp_joints);
    if (!planExecute(arm, plan, node, "Descend to grasp A")) goto codeEnd;

    // (6) Close gripper and attach in both RViz and Gazebo
    gripper.setJointValueTarget(gripper_close);
    if (!planExecute(gripper, plan, node, "Close gripper to pick A")) goto codeEnd;
    gz_attach_pub->publish(std_msgs::msg::Empty());
    attachCylinder(planning_scene, ee_link, touch_links, xCyl, yCyl, zCyl, rCyl, hCyl, node);

    // (7) Lift above A
    arm.setJointValueTarget(pick_above_joints);
    if (!planExecute(arm, plan, node, "Lift above A")) goto codeEnd;

    // (8) Swing over to above B
    arm.setJointValueTarget(place_above_joints);
    if (!planExecute(arm, plan, node, "Move above B")) goto codeEnd;

    // (9) Descend to place at B
    arm.setJointValueTarget(place_grasp_joints);
    if (!planExecute(arm, plan, node, "Descend to place at B")) goto codeEnd;

    // (10) Open gripper and detach in both Gazebo and RViz
    gripper.setJointValueTarget(gripper_open);
    if (!planExecute(gripper, plan, node, "Open gripper at B")) goto codeEnd;
    gz_detach_pub->publish(std_msgs::msg::Empty());
    detachCylinder(planning_scene, ee_link, node);
    addCylinder(planning_scene, xCyl, -yCyl, zCyl, rCyl, hCyl);

    // (11) Lift above B and return home
    arm.setJointValueTarget(place_above_joints);
    if (!planExecute(arm, plan, node, "Lift above B")) goto codeEnd;

    arm.setNamedTarget("home");
    if (!planExecute(arm, plan, node, "Back to home")) goto codeEnd;

    RCLCPP_INFO(node->get_logger(), "Completed");

codeEnd:
    rclcpp::shutdown();
    spinner.join();
    return 0;
}
