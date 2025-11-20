#pragma once

#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

// Pinocchio
#include <pinocchio/spatial/se3.hpp>
#include <pinocchio/spatial/se3-tpl.hpp>
#include <pinocchio/spatial/log.hpp>
#include <pinocchio/spatial/fwd.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/frames.hpp>

// Eigen
#include <Eigen/Geometry>
#include <Eigen/Dense>
#include <Eigen/QR> 

// ROS 
#include <rclcpp/rclcpp.hpp>

// ROS MSGS
#include "geometry_msgs/msg/pose.hpp"


typedef struct State{
    // Joint
    Eigen::VectorXd q;
    Eigen::VectorXd v;

    // Kinematics and Dynamics
    Eigen::MatrixXd J;
    Eigen::MatrixXd mass;
    Eigen::VectorXd gravity;
    Eigen::VectorXd eef_vel;
    
    pinocchio::SE3 oMi;
    int n_var;
    int n_mobile;
    int n_manip;

    // // SCA
    // std::map<std::string, double> sca_gamma;
    // std::map<std::string, Eigen::MatrixXd> sca_dgamma_dq;

}state;

namespace rci_utils
{
    inline bool check_reach(std::vector<pinocchio::SE3> target_list, std::vector<pinocchio::SE3> oMi_list)
    {
        pinocchio::SE3 target_l = target_list[0];
        pinocchio::SE3 target_r = target_list[1];
        pinocchio::SE3 oMi_l = oMi_list[0];
        pinocchio::SE3 oMi_r = oMi_list[1];

        if((pinocchio::log6(oMi_l.inverse() * target_l).toVector().norm())<5e-3
         && (pinocchio::log6(oMi_r.inverse() * target_r).toVector().norm())<5e-3)
        {
            return true;
        }
        else{
            // std::cout<<"Target l :"<<target_l<<std::endl;
            // std::cout<<"Target r :"<<target_r<<std::endl;
            // std::cout<<"oMi l :"<<oMi_l<<std::endl;
            // std::cout<<"oMi r :"<<oMi_r<<std::endl;

            return false;
        }
        
    }

    inline std::pair<bool, std::map<std::string, double>>  check_reach_and_err(std::vector<pinocchio::SE3> target_list, std::vector<pinocchio::SE3> oMi_list)
    {
        pinocchio::SE3 target_l = target_list[0];
        pinocchio::SE3 target_r = target_list[1];
        pinocchio::SE3 oMi_l = oMi_list[0];
        pinocchio::SE3 oMi_r = oMi_list[1];

        double err_l = pinocchio::log6(oMi_l.inverse() * target_l).toVector().norm();
        double err_r = pinocchio::log6(oMi_r.inverse() * target_r).toVector().norm();
        // std::map<std::string, std::pair<bool, double>> res;

        std::pair<bool, std::map<std::string, double>> res;
        std::map<std::string, double> res_dict;
        
        res_dict["left"] = err_l;
        res_dict["right"] = err_r;
                
        if(err_l<5e-3 && err_r<5e-3)
        {
            // res[true] = res_dict;
            return std::make_pair(true, res_dict);
        }
        else{
            // res[false] = res_dict;
            return std::make_pair(false, res_dict);
        }
        
    }

    inline std::vector<Eigen::VectorXd> load_vectors_from_file(const std::string& filename) {
        std::vector<Eigen::VectorXd> loaded_vectors;
        std::ifstream file(filename);

        if (!file.is_open()) {
            std::cerr << "Error: 파일을 열 수 없습니다 - " << filename << std::endl;
            return loaded_vectors; // 비어있는 벡터 반환
        }

        std::string line;
        // 파일의 각 줄을 읽어온다
        while (std::getline(file, line)) {
            // 임시로 각 줄의 숫자들을 저장할 벡터
            std::vector<double> values;
            std::stringstream ss(line);
            double value;

            // 한 줄 안에서 공백으로 구분된 숫자들을 읽어온다
            while (ss >> value) {
                values.push_back(value);
            }

            // 읽어온 숫자들을 Eigen::VectorXd로 변환한다
            if (!values.empty()) {
                Eigen::VectorXd vec(values.size());
                for (size_t i = 0; i < values.size(); ++i) {
                    vec(i) = values[i];
                }
                loaded_vectors.push_back(vec);
            }
        }

        file.close();
        return loaded_vectors;
    }

    inline double clamp(double val, double lo, double hi) {
        if(val < lo) return lo;
        else if (val> hi) return hi;
        else return val;
    }
    


}