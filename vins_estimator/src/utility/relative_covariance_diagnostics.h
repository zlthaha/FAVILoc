#pragma once

#include <ceres/ceres.h>

class Estimator;

// Opt-in posterior diagnostics only. Never changes the optimization problem,
// estimator state or ROS covariance. Called before double2vector changes gauge.
void recordRelativeCovariance(ceres::Problem &problem, Estimator &estimator,
                              const ceres::Solver::Summary &summary);
