#include "rci_h12_controller/server/server_base.hpp"

// Initialize
ActionServerBase::ActionServerBase(std::string name, rclcpp::Node::SharedPtr node_ptr, std::shared_ptr<rci_controller::H12Controller> ctrl):
action_name_(name), node_(node_ptr), ctrl_(ctrl)
{}    