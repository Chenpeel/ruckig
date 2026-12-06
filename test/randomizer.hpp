#pragma once

#include <array>
#include <random>
#include <type_traits>

#include <ruckig/utils.hpp>


template<size_t DOFs, class T>
class Randomizer {
    template<class U> using Vector = ruckig::StandardVector<U, DOFs>;

    std::default_random_engine gen;
    T dist;
    std::uniform_real_distribution<double> uniform_dist;

public:
    explicit Randomizer() { }
    explicit Randomizer(T dist, int local_seed): dist(dist), uniform_dist(std::uniform_real_distribution<double>(0.0, 1.0)) {
        gen.seed(local_seed);
    }

    void fill(Vector<double>& teleop) {
        for (size_t dof = 0; dof < teleop.size(); ++dof) {
            teleop[dof] = dist(gen);
        }
    }

    void fill_or_zero(Vector<double>& teleop, double p) {
        for (size_t dof = 0; dof < teleop.size(); ++dof) {
            teleop[dof] = uniform_dist(gen) < p ? dist(gen) : 0.0;
        }
    }

    void fill(Vector<double>& teleop, const Vector<double>& offset) {
        for (size_t dof = 0; dof < teleop.size(); ++dof) {
            teleop[dof] = dist(gen) + std::abs(offset[dof]);
        }
    }

    void fill_min(Vector<double>& teleop, const Vector<double>& offset) {
        for (size_t dof = 0; dof < teleop.size(); ++dof) {
            teleop[dof] = dist(gen) - std::abs(offset[dof]);
        }
    }
};
