#include "rci_h12_controller/real/real.hpp"


namespace rci_real_robot
{
    H12_Real::H12_Real()
    : Node("rci_h12_real_robot") 
    {
        // Robot Path
        std::string pkg_path = ament_index_cpp::get_package_share_directory("h1_2_description");
        std::string urdf_path = "/h1_2.urdf";

        std::vector<std::string> pkg_dir;
        pkg_dir.push_back(pkg_path);
        std::string urdf_file_name = pkg_dir[0] + urdf_path;

        // Robot Wrapper
        robot_ = std::make_shared<rci_robot::H12Wrapper>(urdf_file_name, pkg_dir, joint_to_lock_list_);
        nq_ = robot_->nq(true);
        nv_ = robot_->nv(true);

        // Controller
        ctrl_ = std::make_shared<rci_controller::H12Controller>(this->get_clock(), robot_, true);

        // 10ms == 100Hz
        timer_ = this->create_wall_timer(std::chrono::milliseconds(2), std::bind(&H12_Real::ctrl_timer, this));

        // Publisher
        oMi_publisher_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("/rci_teleop_simulator/eef_pose", 10);
        target_publisher_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("/rci_teleop_simulator/target_pose", 10);

        // Subscirber 
        joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>("/rci_h12_manager/real/joint_states", 10,std::bind(&H12_Real::joint_state_callback, this, std::placeholders::_1));

        // Real
        target_real_publisher_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("/rci_h12_controller/target_joint_state", 10);


        // TEST
        init_ = true;
    }

    void H12_Real::ctrl_timer()
    {
        if(joint_callback_ok_)
        {
            ctrl_->update_controller(q_,v_);
            
            se3_server_->compute();
            joint_server_ ->compute();

            std::vector<Eigen::VectorXd> qdes_list;
            if(!se3_server_ -> is_running() && !joint_server_ -> is_running())
            {
                if (init_)
                {
                    qinit_ = q_;
                    qdes_list = {qinit_.head(7), qinit_.tail(7)};
                    init_ = false;
                }
                else qdes_list = ctrl_ -> get_desired();

            }
            else{
                qdes_list = ctrl_ -> get_desired();
                // init_ = true;
            }

            // rci_utils::loginfo_vector("Target Joint : ", qdes_list[0], this->get_logger());
            // rci_utils::loginfo_vector("Current Joint q :", q_.head(7).transpose(), this->get_logger());
            // rci_utils::loginfo_vector("Joint Value : ", q_, this->get_logger());
            // rci_utils::loginfo_vector("Joint Velocity : ", v_, this->get_logger());
            
            // rci_utils::logwarn_vector("qdes list left : ", qdes_list[0], this->get_logger());
            // rci_utils::logwarn_vector("qdes list right : ", qdes_list[1], this->get_logger());
            
            // std::cout<<"q pos : "<<q_.transpose()<<std::endl;
            // Target Joint 값이 바뀜 이거 확인필요
            // ctrl_->test_update_qdes(qdes_list);
            this->publish(qdes_list);            
        }
    }

    void H12_Real::joint_state_callback(sensor_msgs::msg::JointState::SharedPtr msg)
    {
        if (!joint_callback_ok_) RCLCPP_INFO(this->get_logger(), "Robot is ready !");
        joint_callback_ok_ = true;
        std::copy(msg->position.begin(), msg->position.begin() + nq_, q_.data());
        std::copy(msg->velocity.begin(), msg->velocity.begin() + nv_, v_.data());
        
    }

    void H12_Real::ar_sensor_callback(geometry_msgs::msg::PoseArray::SharedPtr msg)
    {
        // geometry_msgs::msg::Pose head = msg->poses[0];
        // geometry_msgs::msg::Pose l_wrist = msg->poses[1];
        // geometry_msgs::msg::Pose r_wrist = msg->poses[2];
        
        pinocchio::SE3 head_se3 = pose_msgs_to_se3(msg->poses[0]);
        pinocchio::SE3 lwrist_se3 = pose_msgs_to_se3(msg->poses[1]);
        pinocchio::SE3 rwrist_se3 = pose_msgs_to_se3(msg->poses[2]);
        
        target_l_ = head_se3.inverse() * lwrist_se3;
        target_r_ = head_se3.inverse() * rwrist_se3;
    }

    void H12_Real::initialize()
    {
        q_.setZero(14);
        v_.setZero(14);
        joint_callback_ok_ = false;

        rclcpp::Node::SharedPtr node = this->shared_from_this();
        se3_server_ = std::make_shared<SE3ActionServer>("se3-server", node, ctrl_);
        joint_server_ = std::make_shared<JointPostureActionServer>("joint-posture-server", node, ctrl_);

    }

    void H12_Real::publish(std::vector<Eigen::VectorXd> qdes_list)
    {
        assert((qdes_list.size() == 1 || qdes_list.size() == 2) && "robot must be single/dual arm");
        int nq_arm = (qdes_list.size() == 1) ? nq_ : nq_ / 2;
        
        std_msgs::msg::Float64MultiArray msg;
        msg.data.resize(nq_*2);

        std::copy(qdes_list[0].data(), qdes_list[0].data() + nq_arm, msg.data.begin());
        if (qdes_list.size() == 2) 
        {
            std::copy(qdes_list[1].data(), qdes_list[1].data() + nq_arm, msg.data.begin() + nq_arm);
        }

        target_real_publisher_ -> publish(msg);
    }
    void H12_Real::tracking_publish()
    {
        Eigen::VectorXd target_l_6d = pinocchio::log6(target_l_).toVector();
        Eigen::VectorXd target_r_6d = pinocchio::log6(target_r_).toVector();
        Eigen::VectorXd oMi_l_6d = pinocchio::log6(oMi_l_).toVector();
        Eigen::VectorXd oMi_r_6d = pinocchio::log6(oMi_r_).toVector();
        
        std_msgs::msg::Float64MultiArray msg_target;
        msg_target.data.resize(12);
        std::copy(target_l_6d.data(), target_l_6d.data()+6, msg_target.data.begin());
        std::copy(target_r_6d.data(), target_r_6d.data()+6, msg_target.data.begin()+6);

        std_msgs::msg::Float64MultiArray msg_oMi;
        msg_oMi.data.resize(12);
        std::copy(oMi_l_6d.data(), oMi_l_6d.data()+6, msg_oMi.data.begin());
        std::copy(oMi_r_6d.data(), oMi_r_6d.data()+6, msg_oMi.data.begin()+6);

        target_publisher_->publish(msg_target);
        oMi_publisher_->publish(msg_oMi);
    }
}
