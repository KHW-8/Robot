#ifndef KINEMATICS_H
#define KINEMATICS_H

//////////* Headers *//////////

/* Eigen*/
#include <eigen3/Eigen/Dense>

///////////////////////////////

//////////* Functions *//////////

/* Convert */
auto rotation_matrix_to_rpy(Eigen::Matrix3d R) -> Eigen::Vector3d;

/* Inverse */
auto inverse_transformation_matrix(Eigen::Matrix4d T) -> Eigen::Matrix4d;

/* */
auto adjust_angle(double angle, double left_boundary, double right_boundary) -> std::pair<bool, double>;

/////////////////////////////////

#endif