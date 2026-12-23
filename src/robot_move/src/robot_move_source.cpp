// ROS2 includes
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

// C++ includes
#include <chrono>
#include <memory>
#include <thread>
#include <vector>
#include <string>

// Declare this to reduce verbosity
using MoveGroup = moveit::planning_interface::MoveGroupInterface;
using PlanningScene = moveit::planning_interface::PlanningSceneInterface;
using Pose = geometry_msgs::msg::Pose;

// define the cylinder x,y,z coordinates of the origin, and dimensions - look at empty.sdf
double xCyl=0.5;
double yCyl=0.4;
double zCyl=0.855;
// radius and height
double rCyl=0.016;
double hCyl=0.1;


// define the table x,y of origin (center) and dimensions - look at empty.sdf
double xTab=0.0;
double yTab=0.0;
// here, we slightly decrease z compared to empty.sdf
// double zTab=(0.8-0.1)/2;
double zTab=0.399;
// width, length and height
double wTab=2.0;
double lTab=2.0;
// slightly decrease the heigh
// double hTab=0.79;
double hTab=0.798;

// Create a pose from (x,y,z) and Euler angles
Pose createPose(double x, double y, double z,
                double roll, double pitch, double yaw)
{
    Pose pose;
    pose.position.x = x;
    pose.position.y = y;
    pose.position.z = z;

    tf2::Quaternion quat;
    quat.setRPY(roll, pitch, yaw);
    pose.orientation.x = quat.x();
    pose.orientation.y = quat.y();
    pose.orientation.z = quat.z();
    pose.orientation.w = quat.w();

    return pose;
}

// This function calls a plan and executes if succesfull
// returns true if plan and execution went well
bool planExecute(MoveGroup& group,
                 MoveGroup::Plan& plan,
                 const std::shared_ptr<rclcpp::Node>& node,
                 const std::string& stepName)
{
    // create a plan;
    auto planIndicator = group.plan(plan);

    if (planIndicator == moveit::core::MoveItErrorCode::SUCCESS)
    {
        // if successfull, execute
        // here, print a message for debugging
        RCLCPP_INFO(node->get_logger(), "Execute the step: %s", stepName.c_str());
        // here, we execute the plan
        group.execute(plan);
        return true;
    } else
    {
        RCLCPP_ERROR(node->get_logger(), "Failed the step: %s", stepName.c_str());
        return false;
    }

}
// This function attaches the cylinder to the robot gripper.
// At the moment we attach the cylinder, the cylinder becomes the part
// of the robot and gripper structure - the path planner has to take into
// account this modified geometry later on, or we will have collisions
// during path planning and execution
void attachCylinder(PlanningScene& planScene,
                    double x,
                    double y,
                    double z,
                    double rC,
                    double hC,
                    const std::shared_ptr<rclcpp::Node>& node)
{
    // MoveIt message represing the object attached to the robot and gripper
    moveit_msgs::msg::AttachedCollisionObject aco;

    //  The tool0 link is where the cylinder is attached by the gripper action.
    aco.link_name = "tool0";

    // The reference coordinate frame
    aco.object.header.frame_id = "world";

    // Give it a name
    aco.object.id = "cylinder1";


    // Define the primitive geometry
    // In our case, cylinder
    shape_msgs::msg::SolidPrimitive prim;
    prim.type = prim.CYLINDER;
    prim.dimensions = {hC, rC};

    // Pose of the cylinder
    Pose pose;
    pose.position.x = x;
    pose.position.y = y;
    pose.position.z = z;

    // This will create unrotated orientation.
    pose.orientation.w = 1.0;


    // Push the cylinder into the collision object's vector list
    aco.object.primitives.push_back(prim);

    // Push the pose into the collision object's poses vector list
    aco.object.primitive_poses.push_back(pose);

    // The operation is add since geometry is added
    aco.object.operation = aco.object.ADD;


    // Tell to MoveIt to ignore collision check of the links below with the cylinder
    aco.touch_links = {"left_finger",
                       "right_finger",
                       "gripper_base_link",
                       "gripper_adapter_link",
                       "tool0"};

    // Attach the defined collision object
    planScene.applyAttachedCollisionObjects({aco});
    RCLCPP_INFO(node->get_logger(),
                "Cylinder added as the collision object!");
    rclcpp::sleep_for(std::chrono::milliseconds(500));
}

// This function is used to detach the cylinder once it touches the table
// Undo the operations in attachCylinder
void detachCylinder(PlanningScene& psi,
                    const std::shared_ptr<rclcpp::Node>& node)
{

    // We are undoing what we did in the function attachCylinder
    moveit_msgs::msg::AttachedCollisionObject aco;
    aco.link_name = "tool0";
    aco.object.id = "cylinder1";

    // here we remove
    aco.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    psi.applyAttachedCollisionObjects({aco});

    // Completely remove object from the planning scene
    // fingers now can pull away safely
    psi.removeCollisionObjects({"cylinder1"});
    RCLCPP_INFO(node->get_logger(),
                "Cylinder removed as the collision object!");
    rclcpp::sleep_for(std::chrono::milliseconds(500));
}



// Adds the cylinder as a normal (not attached) collision object at x, y, z (added this to have it in rviz for move planning)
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


// Background thread executor function
void runExecutor(rclcpp::executors::SingleThreadedExecutor* executor)
{
    executor->spin();
}

int main(int argc, char * argv[])
{
    // Initialize ROS2 node and background executor thread
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("control_node");
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spinner(runExecutor, &executor);


    // Initialize MoveGroup interfaces for the arm and gripper,
    // and the planning scene interface

    MoveGroup arm(node, "arm");
    MoveGroup gripper(node, "gripper");
    PlanningScene planning_scene;

    // Define the planning parameters
    arm.setPoseReferenceFrame("base_link");
    arm.setPlanningTime(15.0);
    arm.setMaxVelocityScalingFactor(0.2);
    arm.setMaxAccelerationScalingFactor(0.2);
    arm.setGoalPositionTolerance(0.01);
    arm.setGoalOrientationTolerance(0.05);
    gripper.setGoalJointTolerance(0.002);

    // intermediate pose to avoid failures made by the joint being parallel to the table
    // shoulder_lift_joint - second one = - 60 degrees
    // elbow_joint - third one = - 90 degrees
    std::vector<double> upright_pose = {0.0, 0.35, -0.25, 0.0, 1.47, 0.0};


    // Define the poses for pick and place
    // A is where the cylinder is originally placed - we pick it from here
    // B is where we want to move/place the cylinder

    // The pick sequence is HOME->pAabove->pApre->pAgrasp
    // above A
    // pitch M_PI - To pick/place the gripper should be in the downward position
    Pose pAabove = createPose(xCyl,  yCyl, 0.35, 0.0, M_PI, 0.0);
    // above A but closer
    Pose pApre   = createPose(xCyl,  yCyl, 0.22, 0.0, M_PI , 0.0);
    // gripping pose at A
    Pose pAgrasp = createPose(xCyl,  yCyl, 0.15, 0.0, M_PI, 0.0);

    // We place it at B
    // The place sequence is pBabove->pBpre->pBgrasp
    // yaw of M_PI - rotated by Pi to match base rotation
    Pose pBabove = createPose(xCyl, -yCyl, 0.35, 0.0, M_PI, -M_PI / 2.0);
    Pose pBpre   = createPose(xCyl, -yCyl, 0.22, 0.0, M_PI, -M_PI / 2.0);
    Pose pBgrasp = createPose(xCyl, -yCyl, 0.15, 0.0, M_PI, -M_PI / 2.0);

    // Gripper closed and gripper open
    std::vector<double> gripper_open = {0.005, 0.005};
    std::vector<double> gripper_close = {0.015, 0.015};

    // for planning
    MoveGroup::Plan plan;

    // We need this for Cartesian path planning
    // and for rotating the base to go to B
    std::vector<Pose> cartesianWaypoints;
    // this is for the Cartesian trajectory
    moveit_msgs::msg::RobotTrajectory trajectory;
    const double stepSize = 0.005; // 5mm linear steps
    // how much of the requested straight-line path MoveIt was successfully able to calculate.
    // this will be returned from a function and ideally is 1, the condition will be 0.95
    double fraction = 0.0;
    // for joints
    std::vector<double> currentJoints;


    // ----------------------------------------
    // Here, we add the table as the collision object
    // ----------------------------------------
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



    // ----------------------------------------------
    // Sequence: (0) initial -> (1) home -> (2) gripper open ->(3) pAabove
    // -> (4) pApre -> (5) pAgrasp -> (6) close gripper in A
    // -> (7) pApre -> (8) pAabove -> (9) rotate above B -> (10) pBpre
    // -> (11) pBgrasp -> (12) open gripper -> (13) pBpre -> (14) above B
    // -> (15) home
    // ----------------------------------------------

    // (0) initial -> (1) home
    // Move robot arm to the initial home configuration
    // the home pose is defined using MoveIt setup assistant
    arm.setNamedTarget("home");
    if (!planExecute(arm, plan, node, "Home position.")) goto codeEnd;


    // (1) home -> (2) gripper open
    // Open the gripper before doing anything else
    // to avoid collisions
    gripper.setJointValueTarget(gripper_open);
    if (!planExecute(gripper, plan, node, "Open the gripper.")) goto codeEnd;
    // always wait for hardware to perform a task!
    rclcpp::sleep_for(std::chrono::milliseconds(1000));

    // Adjust joint angles to match your URDF
    arm.setJointValueTarget(upright_pose);
    if (!planExecute(arm, plan, node, "Move to upright shoulder pose")) goto codeEnd;

    
    // (2) gripper open ->(3) pAabove
    // Move above position A
    arm.setPoseTarget(pAabove);
    if (!planExecute(arm, plan, node, "Move above A")) goto codeEnd;

    // (3) pAabove -> (4) pApre
    // Move to pre-grasp point above A
    arm.setPoseTarget(pApre);
    if (!planExecute(arm, plan, node, "Move to pre-grasp A")) goto codeEnd;


    // (4) pApre -> (5) pAgrasp
    // Compute and execute linear Cartesian path downward to prevent finger collision
    cartesianWaypoints.clear();
    cartesianWaypoints.push_back(pAgrasp);
    fraction = arm.computeCartesianPath(cartesianWaypoints, stepSize, trajectory);

    if (fraction >= 0.95)
    {
        RCLCPP_INFO(node->get_logger(), "Straight line to grasp in A position");
        arm.execute(trajectory);
    } else
    {
        RCLCPP_ERROR(node->get_logger(), "PLANNING FAILED: Failed to approach A!");
        goto codeEnd;
    }

    // (5) pAgrasp -> (6) close gripper in A
    gripper.setJointValueTarget(gripper_close);
    if (!planExecute(gripper, plan, node, "Close gripper to pick A")) goto codeEnd;
    rclcpp::sleep_for(std::chrono::milliseconds(1000));



    // Attach the cylinder to the robot and gripper for accurate path planning
    // avoid collisions
    attachCylinder(planning_scene, xCyl, yCyl, zCyl, rCyl, hCyl,node);
    rclcpp::sleep_for(std::chrono::milliseconds(500));

    // (6) close gripper in A -> (7) pApre
    arm.setPoseTarget(pApre);
    if (!planExecute(arm, plan, node, "Go straight up to pApre")) goto codeEnd;

        // (7) pApre -> (8) pAabove
    arm.setPoseTarget(pAabove);
    if (!planExecute(arm, plan, node, "Go to pAabove")) goto codeEnd;

    // (8) pAabove -> (9) rotate to above B
    // Here, we rotate to the B side for 180 degrees
    // However, we need to modify the shoulder joint to avoid elbow drop
    arm.getCurrentState()->copyJointGroupPositions(arm.getCurrentState()->getRobotModel()->getJointModelGroup("arm"), currentJoints);
    currentJoints[0] -= M_PI/2.0; // Rotate base by 180 degrees
    arm.setJointValueTarget(currentJoints);
    if (!planExecute(arm, plan, node, "Rotate to above B")) goto codeEnd;

    // (9) rotate to above B -> (10) pBpre
    arm.setPoseTarget(pBpre);
    if (!planExecute(arm, plan, node, "Move to pBre")) goto codeEnd;

    // (10) pBpre -> (11) pBgrasp
    arm.setPoseTarget(pBgrasp);
    if (!planExecute(arm, plan, node, "Approach to pBgrasp")) goto codeEnd;


    // (11) pBgrasp -> (12) open gripper
    gripper.setJointValueTarget(gripper_open);
    if (!planExecute(gripper, plan, node, "Open gripper at B")) goto codeEnd;
    rclcpp::sleep_for(std::chrono::milliseconds(1000));

    // Detach the cylinder from the gripper
    detachCylinder(planning_scene,node);
    rclcpp::sleep_for(std::chrono::milliseconds(500));

    // (12) open gripper -> (13) pBpre
    cartesianWaypoints.clear();
    cartesianWaypoints.push_back(pBpre);

    fraction = arm.computeCartesianPath(cartesianWaypoints, stepSize, trajectory);

    if (fraction >= 0.95) {
        RCLCPP_INFO(node->get_logger(), "Go to Bpre");
        arm.execute(trajectory);
    } else {
        RCLCPP_ERROR(node->get_logger(), "PLANNING FAILED: Go to Bpre");
        goto codeEnd;
    }



    addCylinder(planning_scene, xCyl, -yCyl, zCyl, rCyl, hCyl);

    // (13) pBpre -> (14) above B
    arm.setPoseTarget(pBabove);
    if (!planExecute(arm, plan, node, "Go above B")) goto codeEnd;

    // (14) above B -> (15) home
    arm.setNamedTarget("home");
    if (!planExecute(arm, plan, node, "Back to home")) goto codeEnd;

    RCLCPP_INFO(node->get_logger(), "Completed");

codeEnd:
    // Shut down
    rclcpp::shutdown();
    spinner.join();
    return 0;
}