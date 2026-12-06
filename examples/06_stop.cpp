#include <iostream>

#include <ruckig/ruckig.hpp>


using namespace ruckig;

int main() {
    // Create instances: the ruckig otg as well as teleop and output parameters
    Ruckig<3> otg(0.01);
    InputParameter<3> teleop;
    OutputParameter<3> output;

    // Set teleop parameters
    teleop.current_position = {0.0, 0.0, 0.5};
    teleop.current_velocity = {0.0, -2.2, -0.5};
    teleop.current_acceleration = {0.0, 2.5, -0.5};

    teleop.target_position = {5.0, -2.0, -3.5};
    teleop.target_velocity = {0.0, -0.5, -2.0};
    teleop.target_acceleration = {0.0, 0.0, 0.5};

    teleop.max_velocity = {3.0, 1.0, 3.0};
    teleop.max_acceleration = {3.0, 2.0, 1.0};
    teleop.max_jerk = {4.0, 3.0, 2.0};

    // Generate the trajectory within the control loop
    std::cout << "t | position" << std::endl;
    bool on_stop_trajectory = false;
    while (otg.update(teleop, output) == Result::Working) {
        std::cout << output.time << " | " << join(output.new_position) << std::endl;

        // Activate stop trajectory after 1s
        if (output.time >= 1.0 && !on_stop_trajectory) {
            std::cout << "Stop immediately." << std::endl;
            on_stop_trajectory = true;

            // Synchronization is disabled so that each DoF stops as fast as possible independently
            teleop.control_interface = ControlInterface::Velocity;
            teleop.synchronization = Synchronization::None;
            teleop.target_velocity = {0.0, 0.0, 0.0};
            teleop.target_acceleration = {0.0, 0.0, 0.0};
            teleop.max_jerk = {12.0, 10.0, 8.0};
        }

        output.pass_to_input(teleop);
    }

    std::cout << "Stop trajectory duration: " << output.trajectory.get_duration() << " [s]." << std::endl;
}
