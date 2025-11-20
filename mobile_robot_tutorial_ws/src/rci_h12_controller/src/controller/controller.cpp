#include "rci_h12_controller/controller/controller.hpp"

namespace rci_controller
{
    H12Controller::H12Controller(rclcpp::Clock::SharedPtr clock, std::shared_ptr<rci_robot::H12Wrapper> robot, bool is_reduced):
     clock_(clock), robot_(robot)
    {
        model_ = robot_->model(is_reduced);
        data_ = robot_->data(is_reduced);

        std::vector<std::string> dual_eef = {"left_wrist_yaw_joint", "right_wrist_yaw_joint"};
        robot_->regist_dual_eef(dual_eef);

        // Solver
        ik_solver_ = std::make_shared<rci_ik_solver::IkSolver>(model_.nq, model_.nv, 0.01);

        // Trajectory
        se3_traj_l_ = std::make_shared<rci_trajectory::SE3CubicTrajectory>("Cubic_SE3_Traj_left");
        se3_traj_r_ = std::make_shared<rci_trajectory::SE3CubicTrajectory>("Cubic_SE3_Traj_right");
        joint_traj_ = std::make_shared<rci_trajectory::JointCubicTrajectory>("joint-traj", model_.nq);

        // Task
        se3Task_l_ = std::make_shared<chanhqp::task::TaskSE3Equality>("se3_task_l");
        jointVelLimitTask_l_ = std::make_shared<chanhqp::task::TaskJointVelocityLimitInequality>("joint-limit-task-l", false);
        jointTask_l_= std::make_shared<chanhqp::task::TaskJointPostureEquality>("joint_posture_task_l");
        
        se3Task_r_ = std::make_shared<chanhqp::task::TaskSE3Equality>("se3_task_r");
        jointVelLimitTask_r_ = std::make_shared<chanhqp::task::TaskJointVelocityLimitInequality>("joint-limit-task-r", false);
        jointTask_r_ = std::make_shared<chanhqp::task::TaskJointPostureEquality>("joint_posture_task_r");

        
        hqp_data_l_ = std::make_shared<chanhqp::data::HQPData>();
        hqp_data_r_ = std::make_shared<chanhqp::data::HQPData>();
        
        q_.setZero(model_.nq); v_.setZero(model_.nq);
        traj_init_ = true;

        state_l_.n_manip = state_r_.n_manip = 7;
        state_l_.n_mobile = state_r_.n_mobile = 0;
        state_l_.n_var = state_l_.n_manip + state_l_.n_mobile;
        state_r_.n_var = state_r_.n_manip + state_r_.n_mobile;

        se3Task_l_ -> Kp(100.0);
        se3Task_r_ -> Kp(100.0);

        init_ctrl_ = true;


        // Velocity Limit
        std::map<std::string, Eigen::VectorXd> joint_vel_limit;
        Eigen::VectorXd u_vel_lim(state_l_.n_manip);
        Eigen::VectorXd l_vel_lim(state_l_.n_manip);
        // URDF
        u_vel_lim << 9, 9, 20, 20, 31.4, 31.4, 31.4;
        l_vel_lim << -9, -9, -20, -20, -31.4, -31.4, -31.4;

        // u_vel_lim << 3, 3, 3, 3, 3, 3, 3;
        // l_vel_lim << -3, -3, -3, -3, -3, -3, -3;

        joint_vel_limit["upper"] = u_vel_lim;
        joint_vel_limit["lower"] = l_vel_lim;
        jointVelLimitTask_l_ -> setJointVelLimit(joint_vel_limit);
        jointVelLimitTask_r_ -> setJointVelLimit(joint_vel_limit);
        
    }

    void H12Controller::update_controller(Eigen::VectorXd q, Eigen::VectorXd v)
    {
        q_ = q;
        v_ = v;

        if(init_ctrl_)
        {
            qdes_list_ = {q.head(state_l_.n_manip), q.tail(state_r_.n_manip)};
            test_q_ = q_;
            init_ctrl_ = false;
        }

        robot_->compute_all_terms(data_, q, v, true);
        
        // dual_oMi_ = robot_->compute_dual_oMi(data_, model_, true);
        // TEST
        dual_oMi_ = robot_->compute_dual_oMi(data_, model_, false);
        dual_jacob_ = robot_->compute_dual_jacobian_local(data_, model_);

        state_l_.q = q_.head(state_l_.n_manip);
        state_r_.q = q_.tail(state_r_.n_manip);

        state_l_.J = dual_jacob_[0];
        state_r_.J = dual_jacob_[1];

        state_l_.oMi = dual_oMi_[0];
        state_r_.oMi = dual_oMi_[1];

    }

    void H12Controller::init_control(std::vector<pinocchio::SE3> target_list, rclcpp::Time stime, rclcpp::Duration duration)
    {
        se3_traj_l_ -> SetStartTime(stime);
        se3_traj_l_ -> SetDuration(duration);
        se3_traj_l_ -> SetGoalSample(target_list[0]);
        se3_traj_l_ -> SetInitSample(dual_oMi_[0]);

        se3_traj_r_ -> SetStartTime(stime);
        se3_traj_r_ -> SetDuration(duration);
        se3_traj_r_ -> SetGoalSample(target_list[1]);
        se3_traj_r_ -> SetInitSample(dual_oMi_[1]);    

        hqp_data_l_->initialize_all_data();
        hqp_data_r_->initialize_all_data();

        hqp_data_l_ -> addTask(se3Task_l_, 1);
        hqp_data_r_ -> addTask(se3Task_r_, 1);
        hqp_data_l_ -> addTask(jointVelLimitTask_l_, 0);
        hqp_data_r_ -> addTask(jointVelLimitTask_r_, 0);
    }

    bool H12Controller::control(rclcpp::Time ctime)
    {
        std::vector<pinocchio::SE3> target = {se3_traj_l_->GetGoalSample(), se3_traj_r_->GetGoalSample()};
        auto [is_finished, error_dict] = rci_utils::check_reach_and_err(target, dual_oMi_);
        err_l_ = error_dict["left"];
        err_r_ = error_dict["right"];

        se3_traj_l_ -> SetCurrentTime(ctime);
        se3Task_l_ -> getSE3Traj(se3_traj_l_ -> computeNext());
        se3_traj_r_ -> SetCurrentTime(ctime);
        se3Task_r_ -> getSE3Traj(se3_traj_r_ -> computeNext());

        hqp_data_l_ -> compute_problem_data(state_l_);
        hqp_data_r_ -> compute_problem_data(state_r_);

        Eigen::VectorXd qdes_l = state_l_.q + hqp_data_l_ -> solve() * 0.002;
        Eigen::VectorXd qdes_r = state_r_.q + hqp_data_r_ -> solve() * 0.002;

        qdes_list_ = {qdes_l, qdes_r};
        
        return is_finished;
    }

    void H12Controller::init_joint_posture(Eigen::VectorXd target_joint, rclcpp::Time stime, rclcpp::Duration duration)
    {

        joint_traj_ -> SetStartTime(stime);
        joint_traj_ -> SetDuration(duration);
        joint_traj_ -> SetGoalSample(target_joint);
        joint_traj_ -> SetInitSample(q_);
        // joint_traj_ -> SetInitSample(q_);
    }

    bool H12Controller::joint_posture(rclcpp::Time ctime)
    {
        joint_traj_ -> SetCurrentTime(ctime);
        auto ref = joint_traj_ -> computeNext();
        qdes_list_ = {ref.head(state_l_.n_manip), ref.tail(state_r_.n_manip)};

        auto q_target = joint_traj_ -> GetGoalSample();
        if ((q_target - q_).norm() < 5e-3)
        {
            return true;
        }
        else return false;
    }
    

}