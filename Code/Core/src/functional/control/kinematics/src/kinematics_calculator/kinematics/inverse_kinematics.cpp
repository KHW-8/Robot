#include "inverse_kinematics.h"
#include "kinematics.h"
#include "math.h"

//////////* Headers *//////////

/* Core */
#include "utility.hpp"
#include "math.h"

/* Eigen */
#include <eigen3/Eigen/src/Core/Matrix.h>

/* ROS */
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>

/* STD */
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <vector>

/* SymEngine */
#include <symengine/basic.h>
#include <symengine/integer.h>
#include <symengine/matrices/transpose.h>
#include <symengine/matrix.h>
#include <symengine/real_double.h>

///////////////////////////////


//////////* Global Variables *//////////

extern double link1;
extern double link2;
extern double link3;
extern double link4;
extern double gripper_max_length;

////////////////////////////////////////

/////////////* Functions */////////////

auto InverseKinematics::calculate(SymEngine::DenseMatrix T, std::map<uint8_t, std::pair<double, double> > angle_interval_map) -> std::vector<Solution> {
    /* Check whether all elements are number */
    auto res = to_eigen_matrix(T);
    if (!res.first)
        return {};

    return calculate(
        res.second,
        angle_interval_map
    );
}

auto InverseKinematics::calculate(Eigen::Matrix4d T, std::map<uint8_t, std::pair<double, double> > angle_interval_map) -> std::vector<Solution> {
    /*
     * This transformation matrix have 4 inverse kinematics solutions
     * 1    Θ1       Θ5         +           +
     * 2    Θ1       Θ5         +           -
     * 3    Θ1 + Π   Θ5 + Π     -           +
     * 4    Θ1 + Π   Θ5 + Π     -           -
     */
    std::vector<Solution> solutions;

    // Get needed elements from transformation matrix
    const auto& r11 = T(0, 0);
    const auto& r12 = T(0, 1);
    const auto& r13 = T(0, 2);
    const auto& r21 = T(1, 0);
    const auto& r22 = T(1, 1);
    const auto& r23 = T(1, 2);
    const auto& r33 = T(2, 2);
    const auto& px = T(0, 3);
    const auto& py = T(1, 3);
    const auto& pz = T(2, 3);

    /* The first two solution */
    /*
     * Θ1
     * 
     * px = (a2*c2 + a3*c23 + (d5 + d6)s234)*c1
     * py = (a2*c2 + a3*c23 + (d5 + d6)s234)*s1
     * 
     * Θ1 = atan2(py, px)
     *    = atan2(s1, c1)
     */
    const auto& theta1 = rad_to_deg(std::atan2(py, px));
    const auto& theta1_prime = rad_to_deg(std::atan2(nsimplify(-py), nsimplify(-px)));

    /* 
     * Θ5
     *
     * (1) 
     * r11 = -s1*s5 + c1*c5*c234 
     * r21 = c1*s5 + s1*c5*c234

     * Set A = r11*s1 - r21*c1
     *       = -s1^2*s5 + s1*c1*c5*c234 - c1^2*s5 - s1*c1*c5*c234
     *       = -(s1^2*s5 + c1^2*s5)
     *       = -s5
     *
     * (2)
     * r12 = -s1*c5 - c1*s5*c234
     * r22 = c1*c5 -s1*s5*c234
     * 
     * Set B = r12*s1 - r22*c1
     *       = -s1^2*c5 + s1*c1*s5*c234 - c1^2*c5 - s1*c1*s5*c234
     *       = -(s1^2*c5 + c1^2*c5)
     *       = -c5
     *
     * (3)
     * Θ5 = atan2(A, B)
     *    = atan2(-s5, -c5)
     *    = atan2(s5, c5)
     */
    auto A = nsimplify(r11*std::sin(deg_to_rad(theta1)) - r21*std::cos(deg_to_rad(theta1)));
    auto B = nsimplify(r12*std::sin(deg_to_rad(theta1)) - r22*std::cos(deg_to_rad(theta1)));
    const auto& theta5 = rad_to_deg(std::atan2(A, B));

    A = nsimplify(r11*std::sin(deg_to_rad(theta1_prime)) - r21*std::cos(deg_to_rad(theta1_prime)));
    B = nsimplify(r12*std::sin(deg_to_rad(theta1_prime)) - r22*std::cos(deg_to_rad(theta1_prime)));
    const auto& theta5_prime = rad_to_deg(std::atan2(A, B));
    
    /*
     * Θ2 + Θ3 + Θ4
     *
     * (1)
     * r13 = s234*⋅c1
     * r23 = s234*⋅21
     *
     * r13*c1 + r23*s1 = s234*⋅c1^2 + s234*⋅s1^2
     *                 = s234
     *  
     * (2)
     * r33 = c234
     *
     * (3)
     * Θ234 = atan2(r13*c1 + r23*s1, r33)
     *      = atan2(s234, c234)
     */
    auto s234 = r13*std::cos(deg_to_rad(theta1)) + r23*std::sin(deg_to_rad(theta1));
    auto c234 = r33;
    const auto theta234 = rad_to_deg(std::atan2(s234, c234)); 

    s234 = r13*std::cos(deg_to_rad(theta1_prime)) + r23*std::sin(deg_to_rad(theta1_prime));
    const auto theta234_prime = rad_to_deg(std::atan2(s234, c234)); 

    auto v = calculate_theta2_theta3_theta4(px, py, pz, theta1, theta234);
    for (auto& s : v) {
        s.theta_value_map[1] = theta1;
        s.theta_value_map[5] = theta5;
    }

    solutions.insert(solutions.end(), v.begin(), v.end());

    /* The last two solution */
    v = calculate_theta2_theta3_theta4(px, py, pz, theta1_prime, theta234_prime);
    for (auto& s : v) {
        s.theta_value_map[1] = theta1_prime;
        s.theta_value_map[5] = theta5_prime;
    }

    solutions.insert(solutions.end(), v.begin(), v.end());

    adjust_solutions(solutions, angle_interval_map);
    filter_solutions(solutions, angle_interval_map);

    return solutions;
}

auto InverseKinematics::calculate(Eigen::Vector3d P, double pitch, std::map<uint8_t, std::pair<double, double> > angle_interval_map) -> std::vector<Solution> {
    std::vector<Solution> solutions;

    // Get needed elements 
    auto px = P.x();
    auto py = P.y();
    auto pz = P.z();

    /* The first two solution */
    // Θ1
    const auto& theta1 = rad_to_deg(std::atan2(py, px));
    const auto& theta1_prime = rad_to_deg(std::atan2(nsimplify(-py), nsimplify(-px)));

    // Θ5
    const auto& theta5 = 0;
    
    // Θ2 + Θ3 + Θ4
    const auto& theta234 = pitch; 

    auto v = calculate_theta2_theta3_theta4(px, py, pz, theta1, theta234);
    for (auto& s : v) {
        s.theta_value_map[1] = theta1;
        s.theta_value_map[5] = theta5;
    }

    solutions.insert(solutions.end(), v.begin(), v.end());

    /* The last two solution */
    v = calculate_theta2_theta3_theta4(px, py, pz, theta1_prime, theta234);
    for (auto& s : v) {
        s.theta_value_map[1] = theta1_prime;
        s.theta_value_map[5] = theta5;
    }

    solutions.insert(solutions.end(), v.begin(), v.end());

    adjust_solutions(solutions, angle_interval_map);
    filter_solutions(solutions, angle_interval_map);

    return solutions;
}


auto InverseKinematics::calculate_theta2_theta3_theta4(double px, double py, double pz,double theta1, double theta234) -> std::vector<Solution> {
    /* Θ3
     * (1)
     * Set A = a2*c2 + a3c23
     * Set B = a2*s2 + a3s23
     *
     * (2)
     * px = (a2*c2 + a3c23 + (d5 + d6)*s234)*c1
     *    = (A + (d5 + d6)*s234)*c1
     *
     * py = (a2*c2 + a3c23 - (d5 + d6)*s234)*s1
     *    = (A + (d5 + d6)*s234)*s1
     * 
     * px*c1 + py*s1 = (A + (d5 + d6)*s234)*c1^2 + (A + (d5 + d6)*s234)*s1^2
     *               = A + (d5 + d6)*s234
     * 
     * A = px*c1 + py*s1 - (d5 + d6)*s234
     *
     * (3)
     * pz = -(a2*s2 + a3s23) + d1 + (d5 + d6)*c234
     *    = -B + d1 + (d5 + d6)*c234
     *
     * B = d1 + (d5 + d6)*c234 - pz
     *
     * (4)
     * A^2 + B^2 = a2^2 + a3^2 + 2a2*a3*(c2c23 + s2s23)
     *           = a2^2 + a3^2 + 2a2*a3*c3
     *
     * c3 = (A^2 + B^2 - a2^2 - a3^2) / 2a2*a3
     */

     
    // First solution
    const auto& A = px*std::cos(deg_to_rad(theta1)) + py*std::sin(deg_to_rad(theta1)) - (link4 + gripper_max_length)*std::sin(deg_to_rad(theta234));
    const auto& B = link1 + (link4 + gripper_max_length)*std::cos(deg_to_rad(theta234)) - pz; 
    const auto& c3 = (std::pow(A, 2) + std::pow(B, 2) - std::pow(link2, 2) - std::pow(link3, 2))/(2*link2*link3);
    const auto& s3 = std::sqrt(1 - std::pow(c3, 2));

    const auto& theta3 = rad_to_deg(std::atan2(s3, c3));
    const auto& theta3_prime = rad_to_deg(std::atan2(nsimplify(-s3), c3));

    auto s1 = calculate_theta2_theta4(theta3, theta234, A, B);
    s1.theta_value_map[3] = theta3;
    
    // Second solution
    auto s2 = calculate_theta2_theta4(theta3_prime, theta234, A, B);
    s2.theta_value_map[3] = theta3_prime;

    return { s1, s2 };
}

auto InverseKinematics::calculate_theta2_theta4(double theta3, double theta234, double A, double B) -> Solution {
    /* Θ2
     * (1)
     * Set C = a2 + a3*c3
     * Set D = a3s3

     * (2)
     * A = a2*c2 + a3c23 
     *   = a2*c2 + a3(c2c3 - s2s3) 
     *   = (a2 + a3c3)*c2 - (a3s3)s2 
     *   = C*c2 - D*s2                      (1)
     *
     * B = a2*s2 + a3s23 
     *   = a2*c2 + a3(s2c3 + s3s2) 
     *   = (a2 + a3c3)*s2 + (a3s3)c2 
     *   = C*s2 + D*c2                      (2)
     * 
     * (3)
     * r = √(C^2 + D^2)
     * C = r*cos(γ)
     * D = r*sin(γ)
     * γ = atan2(D, C)
     * 
     * (4)
     * then substitude C and D into equations (1) and (2)
     * A/r = cγ*c2 - sγ*s2 = c(γ + Θ2)
     * B/r = cγ*s2 + sγ*c2 = s(γ + Θ2)
     * γ + Θ2 = atan2(B/r, A/r) = atan2(B, A)
     * 
     * (5)
     * Θ2 = atan2(B, A) - γ = atan2(B, A) - atan2(D, C)
     */
    const auto C = link2 + link3*std::cos(deg_to_rad(theta3)); 
    const auto D = link3*std::sin(deg_to_rad(theta3)); 
    const auto& theta2 = rad_to_deg(std::atan2(B, A) - std::atan2(D, C));

    /* Θ4
     * Θ4 = Θ234 - Θ2 - Θ3
     */
    const auto& theta4 = theta234 - theta2 - theta3;

    Solution s;
    s.theta_value_map[2] = theta2;
    s.theta_value_map[4] = theta4;

    return s;
}

auto InverseKinematics::adjust_solutions(std::vector<Solution>& solutions, 
                                         std::map<uint8_t, std::pair<double, double> > angle_interval_map) -> void 
{
    size_t i = 1;

    for (auto it = solutions.begin(); it != solutions.end(); it++, i++) {
        for (auto& pair : it->theta_value_map) {
            const auto& theta_id = pair.first;
            auto theta = pair.second;

            auto it2 = angle_interval_map.find(theta_id);
            if (it2 == angle_interval_map.end()) 
                continue;

            const auto& left_boundary = it2->second.first;
            const auto& right_boundary = it2->second.second;

            auto res = adjust_angle(theta, left_boundary, right_boundary);
            if (res.first)
                pair.second = res.second;
        }
    }
}

auto InverseKinematics::filter_solutions(std::vector<Solution>& solutions, 
                                         std::map<uint8_t, std::pair<double, double> > angle_interval_map) -> void 
{
    std::vector<size_t> v;
    size_t i = 0;

    for (auto it = solutions.begin(); it != solutions.end(); it++, i++) {
        for (auto& pair : it->theta_value_map) {
            const auto& theta_id = pair.first;
            const auto& theta = pair.second;

            auto it2 = angle_interval_map.find(theta_id);
            if (it2 == angle_interval_map.end()) {
                v.emplace_back(i);
                break;
            }

            const auto& left_boundary = it2->second.first;
            const auto& right_boundary = it2->second.second;

            if (!is_in_interval(theta, { left_boundary, right_boundary })) {
                v.emplace_back(i);
                break;
            }
        }
    }

    for (auto it = v.rbegin(); it != v.rend(); it++)  
        solutions.erase(solutions.begin() + *it);
}


///////////////////////////////////////