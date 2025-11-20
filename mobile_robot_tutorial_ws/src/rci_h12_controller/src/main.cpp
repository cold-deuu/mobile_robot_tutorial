#include "rclcpp/rclcpp.hpp"
#include "rci_h12_controller/simulator/simulator.hpp"
#include "rci_h12_controller/real/real.hpp"


// int main(int argc, char ** argv)
// {
//     rclcpp::init(argc, argv);
//     auto node = std::make_shared<rci_simulator::H12_Simulator>();
//     node->initialize();
//     rclcpp::spin(node);
//     rclcpp::shutdown();
//     return 0;
// }

#define ANSI_COLOR_BLUE    "\033[94m"
#define ANSI_COLOR_RED     "\033[91m"
#define ANSI_COLOR_RESET   "\033[0m"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    const std::vector<std::string> args(argv, argv + argc);
    std::string mode = "sim";

    for (size_t i = 1; i < args.size(); ++i) {
        if (args[i] == "--mode" && i + 1 < args.size()) {
            mode = args[i + 1];
            break;
        }
    }


    if (mode == "real" || mode == "robot") {
        auto node = std::make_shared<rci_real_robot::H12_Real>();
        RCLCPP_INFO(rclcpp::get_logger("main"), ANSI_COLOR_RED "[Real Robot Node]" ANSI_COLOR_RESET"is loading");

        node -> initialize();
        rclcpp::spin(node);
        rclcpp::shutdown();
    } 
    else if (mode == "sim" || mode == "simulator") {
        auto node = std::make_shared<rci_simulator::H12_Simulator>();
        RCLCPP_INFO(rclcpp::get_logger("main"), ANSI_COLOR_BLUE "[Simulator Node]" ANSI_COLOR_RESET"is loading");

        node -> initialize();
        rclcpp::spin(node);
        rclcpp::shutdown();
    } 
    else {
        std::cerr << "Error: Invalid mode '" << mode << "'. Use 'real' or 'sim'." << std::endl;
        rclcpp::shutdown();
        return -1;
    }

    return 0;
}