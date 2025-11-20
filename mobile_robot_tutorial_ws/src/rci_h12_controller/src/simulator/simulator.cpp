#include "rci_h12_controller/simulator/simulator.hpp"
#include "pinocchio/algorithm/rnea.hpp"

namespace rci_simulator
{
    H12_Simulator::H12_Simulator()
    : Node("rci_h12_simulator") 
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

        // 2ms == 500Hz
        timer_ = this->create_wall_timer(std::chrono::milliseconds(2), std::bind(&H12_Simulator::ctrl_timer, this));

        // Publisher
        publisher_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("/mujoco_ctrl", 10);

        // Subscirber 
        joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>("/mujoco/joint_states", 10,std::bind(&H12_Simulator::joint_state_callback, this, std::placeholders::_1));

        // Initialize
        init_ = true;

        // Timer
        timer_ = this->create_wall_timer(std::chrono::milliseconds(2), std::bind(&H12_Simulator::ctrl_timer, this));

    }

    void H12_Simulator::ctrl_timer()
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
                    qdes_list_before_ = qdes_list;
                    init_ = false;
                }
                else qdes_list = ctrl_ -> get_desired();

            }
            else{
                qdes_list = ctrl_ -> get_desired();
            }

            // clamping
            qdes_list = this->clamping_vector(qdes_list);
            this->publish(qdes_list);  

        }
    }


    void H12_Simulator::joint_state_callback(sensor_msgs::msg::JointState::SharedPtr msg)
    {
        joint_callback_ok_ = true;
        std::copy(msg->position.begin(), msg->position.begin() + nq_, q_.data());
        std::copy(msg->velocity.begin(), msg->velocity.begin() + nv_, v_.data());
        
    }

    void H12_Simulator::initialize()
    {
        q_.setZero(14);
        v_.setZero(14);
        joint_callback_ok_ = false;

        rclcpp::Node::SharedPtr node = this->shared_from_this();
        se3_server_ = std::make_shared<SE3ActionServer>("se3-server", node, ctrl_);
        joint_server_ = std::make_shared<JointPostureActionServer>("joint-posture-server", node, ctrl_);        
    }

    void H12_Simulator::publish(std::vector<Eigen::VectorXd> qdes_list)
    {
        assert((qdes_list.size() == 1 || qdes_list.size() == 2) && "robot must be single/dual arm");
        int nq_arm = (qdes_list.size() == 1) ? nq_ : nq_ / 2;
        
        std_msgs::msg::Float64MultiArray msg;
        msg.data.resize(nq_);

        std::copy(qdes_list[0].data(), qdes_list[0].data() + nq_arm, msg.data.begin());
        if (qdes_list.size() == 2) 
        {
            std::copy(qdes_list[1].data(), qdes_list[1].data() + nq_arm, msg.data.begin() + nq_arm);
        }

        publisher_->publish(msg);
    }


    std::vector<Eigen::VectorXd> H12_Simulator::clamping_vector(std::vector<Eigen::VectorXd> qdes_list)
    {
        std::vector<Eigen::VectorXd> clamped_qdes = qdes_list;
        Eigen::VectorXd l_limit_l(7), l_limit_u(7);
        Eigen::VectorXd r_limit_l(7), r_limit_u(7);
        
        l_limit_l << -3.14, -0.38, -2.66, -0.95, -3.01, -0.47, -1.27;
        l_limit_u << 1.57, 3.4, 3.01, 3.18, 2.75, 0.47, 1.27;

        r_limit_l << -3.14, -3.4, -3.01, -0.95, -2.75, -0.47, -1.27;
        r_limit_u << 1.57, 0.38, 2.66, 3.18, 3.01, 0.47, 1.27;

        std::vector<Eigen::VectorXd> limit_list_l, limit_list_u;
        limit_list_l = {l_limit_l, r_limit_l};
        limit_list_u = {l_limit_u, r_limit_u};

        for (int i=0; i<clamped_qdes.size(); i++)
        {
            for (int j=0; j<clamped_qdes[i].size(); j++)
            {
                std::cout<<"i :"<<i<<" j: "<<j<<std::endl;
                clamped_qdes[i](j) = rci_utils::clamp(clamped_qdes[i](j), limit_list_l[i](j), limit_list_u[i](j));
            }
        }

        return clamped_qdes;
    }

}
