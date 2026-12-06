// This example shows the usage of intermediate waypoints. It will only work with Ruckig Pro or enabled cloud API.

#include <iostream>

#include <ruckig/ruckig.hpp>


using namespace ruckig;

int main() {
    double control_cycle = 0.01;
    size_t DOFs = 3;
    size_t max_number_of_waypoints = 10;  // for memory allocation

    // Create instances: the Ruckig OTG as well as teleop and output parameters
    Ruckig<DynamicDOFs> otg(DOFs, control_cycle, max_number_of_waypoints);
    InputParameter<DynamicDOFs> teleop(DOFs);
    OutputParameter<DynamicDOFs> output(DOFs, max_number_of_waypoints);

    // Set teleop parameters
    teleop.current_position = {0.2, 0.0, -0.3};
    teleop.current_velocity = {0.0, 0.2, 0.0};
    teleop.current_acceleration = {0.0, 0.6, 0.0};

    teleop.intermediate_positions = {
        {1.4, -1.6, 1.0},
        {-0.6, -0.5, 0.4},
        {-0.4, -0.35, 0.0},
        {0.8, 1.8, -0.1}
    };

    teleop.target_position = {0.5, 1.0, 0.0};
    teleop.target_velocity = {0.2, 0.0, 0.3};
    teleop.target_acceleration = {0.0, 0.1, -0.1};

    teleop.max_velocity = {1.0, 2.0, 1.0};
    teleop.max_acceleration = {3.0, 2.0, 2.0};
    teleop.max_jerk = {6.0, 10.0, 20.0};

    std::cout << "t | position" << std::endl;
    double calculation_duration = 0.0;
    while (otg.update(teleop, output) == Result::Working) {
        std::cout << output.time << " | " << join(output.new_position) << std::endl;

        output.pass_to_input(teleop);

        if (output.new_calculation) {
            calculation_duration = output.calculation_duration;
        }
    }

    std::cout << "Reached target position in " << output.trajectory.get_duration() << " [s]." << std::endl;
    std::cout << "Calculation in " << calculation_duration << " [µs]." << std::endl;
}
