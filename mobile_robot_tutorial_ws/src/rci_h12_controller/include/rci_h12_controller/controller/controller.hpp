#pragma once

// ROS
#include "rclcpp/rclcpp.hpp"

// ROS MSGS
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_array.hpp"

// RCI H12 WRAPPER
#include "rci_h12_controller/robot/robot_wrapper.hpp"

// RCI IK SOLVER
#include "rci_h12_controller/solver/ik_solver.hpp"

// RCI TRAJECTORY
#include "rci_h12_controller/trajectory/se3_traj.hpp"
#include "rci_h12_controller/trajectory/joint_traj.hpp"

// RCI UTILS
#include "rci_h12_controller/utils/logger.hpp"
#include "rci_h12_controller/utils/math.hpp"
#include "rci_h12_controller/utils/utils.hpp"

// RCI HOLISTIC CONTROLLER : TASK
#include <rci_h12_controller/task/task_se3_equality.hpp>
// #include <rci_h12_controller/task/task_sca_inequality.hpp>
#include <rci_h12_controller/task/task_base_fix_equality.hpp>
#include <rci_h12_controller/task/task_joint_posture_equality.hpp>
#include <rci_h12_controller/task/task_joint_velocity_limit_inequality.hpp>

// RCI HOLISTIC CONTROLLER : CONSTRAINT
#include <rci_h12_controller/constraint/constraint_equality.hpp>
#include <rci_h12_controller/constraint/constraint_inequality.hpp>

// RCI HOLISTIC CONTROLLER : HQP Data
#include <rci_h12_controller/data/hqp_data.hpp>


// // SUMMIT UR5 SELF COLLISION AVOIDANCE
// #include <sca_pkg/ur5e_sca_manager/ur5e_sca_manager.hpp>


// C++
#include <vector>
#include <string>

namespace rci_controller
{
    class H12Controller
    {
        public:
            H12Controller(rclcpp::Clock::SharedPtr clock, std::shared_ptr<rci_robot::H12Wrapper> robot, bool is_reduced = false);
            ~H12Controller(){};
            
            rclcpp::Clock::SharedPtr clock_;
            std::shared_ptr<rci_robot::H12Wrapper> robot_;
            std::shared_ptr<rci_ik_solver::IkSolver> ik_solver_;
            std::shared_ptr<rci_trajectory::SE3CubicTrajectory> se3_traj_l_;
            std::shared_ptr<rci_trajectory::SE3CubicTrajectory> se3_traj_r_;
            std::shared_ptr<rci_trajectory::JointCubicTrajectory> joint_traj_;


            // RCI HQP Controller : Task
            std::shared_ptr<chanhqp::task::TaskSE3Equality> se3Task_l_;
            std::shared_ptr<chanhqp::task::TaskJointPostureEquality> jointTask_l_;
            std::shared_ptr<chanhqp::task::TaskJointVelocityLimitInequality> jointVelLimitTask_l_;
            
            std::shared_ptr<chanhqp::task::TaskSE3Equality> se3Task_r_;
            std::shared_ptr<chanhqp::task::TaskJointPostureEquality> jointTask_r_;
            std::shared_ptr<chanhqp::task::TaskJointVelocityLimitInequality> jointVelLimitTask_r_;


            // RCI HQP Controller : Solver
            std::shared_ptr<chanhqp::data::HQPData> hqp_data_l_, hqp_data_r_;



            std::vector<pinocchio::SE3> get_dual_oMi(){
                return dual_oMi_;
            }

            std::vector<Eigen::VectorXd> get_desired()
            {
                return qdes_list_;
            }

            // State Ruturn
            std::vector<State> state()
            {
                std::vector<State> state = {state_l_, state_r_};
                return state;
            }

            // Pinocchio
            pinocchio::Model model_;
            pinocchio::Data data_;

            // Clock
            void update_controller(Eigen::VectorXd q, Eigen::VectorXd v);

            // SE3 Control
            void init_control(std::vector<pinocchio::SE3> target_list, rclcpp::Time stime, rclcpp::Duration duration);
            bool control(rclcpp::Time ctime);
            
            // Joint Control
            void init_joint_posture(Eigen::VectorXd target_joint, rclcpp::Time stime, rclcpp::Duration duration);
            bool joint_posture(rclcpp::Time ctime);

            Eigen::VectorXd q_;
            double err_l_, err_r_;


        private:

            std::vector<pinocchio::SE3> dual_oMi_;
            std::vector<Eigen::MatrixXd> dual_jacob_;
            std::vector<Eigen::VectorXd> qdes_list_;

            Eigen::VectorXd v_;
            bool traj_init_, init_ctrl_;

            State state_l_, state_r_;
            
            Eigen::VectorXd test_q_;

            std::vector<std::vector<Eigen::VectorXd>> qref_list_;
            int total_ref_idx_, current_idx_;
            

    };
}