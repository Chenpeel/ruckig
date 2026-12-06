#include <iostream>

// Include Eigen before Ruckig
#include <Eigen/Core> // Version 3.4 or later

#include <ruckig/ruckig.hpp>


using namespace ruckig;

int main() {
    // Create instances: the Ruckig OTG as well as teleop and output parameters
    Ruckig<3, EigenVector> otg(0.01);  // control cycle
    InputParameter<3, EigenVector> teleop;
    OutputParameter<3, EigenVector> output;

    Eigen::Vector3d start_position;
    start_position << 0.0, 0.0, 0.5; // Eigen 3.4 also supports construction via an initializer list...

    Eigen::Vector3d position_diff;
    position_diff << 5.0, -2.0, -4.0;

    // Set teleop parameters
    teleop.current_position = start_position;
    teleop.current_velocity = {0.0, -2.2, -0.5};
    teleop.current_acceleration = {0.0, 2.5, -0.5};

    teleop.target_position = start_position + position_diff;
    teleop.target_velocity = {0.0, -0.5, -2.0};
    teleop.target_acceleration = {0.0, 0.0, 0.5};

    teleop.max_velocity = {3.0, 1.0, 3.0};
    teleop.max_acceleration = {3.0, 2.0, 1.0};
    teleop.max_jerk = {4.0, 3.0, 2.0};

    // Generate the trajectory within the control loop
    std::cout << "t | position" << std::endl;
    while (otg.update(teleop, output) == Result::Working) {
        std::cout << output.time << " | " << join(output.new_position) << std::endl;

        output.pass_to_input(teleop);
    }

    std::cout << "Trajectory duration: " << output.trajectory.get_duration() << " [s]." << std::endl;
}
