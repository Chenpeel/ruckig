#include <iostream>

#include <ruckig/ruckig.hpp>


template<class T, size_t DOFs>
class MinimalVector {
    T data[DOFs];

public:
    MinimalVector() { }
    MinimalVector(std::initializer_list<T> a) {
        std::copy_n(a.begin(), DOFs, std::begin(data));
    }

    T operator[](size_t i) const {
        return data[i];
    }

    T& operator[](size_t i) {
        return data[i];
    }

    size_t size() const {
        return DOFs;
    }

    bool operator==(const MinimalVector<T, DOFs>& rhs) const {
        for (size_t dof = 0; dof < DOFs; ++dof) {
            if (data[dof] != rhs[dof]) {
                return false;
            }
        }
        return true;
    }
};


using namespace ruckig;

int main() {
    // Create instances: the Ruckig OTG as well as teleop and output parameters
    Ruckig<3, MinimalVector> otg(0.01);  // control cycle
    InputParameter<3, MinimalVector> teleop;
    OutputParameter<3, MinimalVector> output;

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
    while (otg.update(teleop, output) == Result::Working) {
        std::cout << output.time << " | " << join(output.new_position) << std::endl;

        output.pass_to_input(teleop);
    }

    std::cout << "Trajectory duration: " << output.trajectory.get_duration() << " [s]." << std::endl;
}
