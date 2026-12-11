#include "relative_covariance_diagnostics.h"
#include "relative_covariance_math.h"
#include "../estimator.h"
#include <ceres/covariance.h>
#include <Eigen/Eigenvalues>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <limits>

namespace
{
// Fix only the four global gauge coordinates in a diagnostic clone. The first
// pose's two tilt directions remain free. VINS analytic Jacobians encode their
// six local columns in the first six ambient columns (as PoseLocalParameterization
// does), so this Jacobian deliberately follows that convention.
class GaugeTiltParameterization : public ceres::LocalParameterization
{
public:
    explicit GaugeTiltParameterization(const double *pose)
    {
        const Eigen::Quaterniond q(pose[6], pose[3], pose[4], pose[5]);
        const Eigen::Vector3d yaw_axis = q.conjugate() * Eigen::Vector3d::UnitZ();
        basis_.col(0) = yaw_axis.unitOrthogonal();
        basis_.col(1) = yaw_axis.cross(basis_.col(0)).normalized();
    }
    bool Plus(const double *x, const double *delta, double *out) const override
    {
        Eigen::Map<Eigen::Vector3d> output_position(out);
        output_position = Eigen::Map<const Eigen::Vector3d>(x);
        const Eigen::Vector3d angle = basis_ * Eigen::Map<const Eigen::Vector2d>(delta);
        const Eigen::Quaterniond q(x[6], x[3], x[4], x[5]);
        Eigen::Map<Eigen::Quaterniond> result(out + 3);
        result = (q * Eigen::Quaterniond(1, .5 * angle.x(), .5 * angle.y(),
                                         .5 * angle.z())).normalized();
        return true;
    }
    bool ComputeJacobian(const double *, double *jacobian) const override
    {
        Eigen::Map<Eigen::Matrix<double, 7, 2, Eigen::RowMajor>> J(jacobian);
        J.setZero();
        J.block<3, 2>(3, 0) = basis_;
        return true;
    }
    int GlobalSize() const override { return 7; }
    int LocalSize() const override { return 2; }
    Eigen::Matrix<double, 6, 2> lift() const
    {
        Eigen::Matrix<double, 6, 2> B = Eigen::Matrix<double, 6, 2>::Zero();
        B.bottomRows<3>() = basis_;
        return B;
    }
private:
    Eigen::Matrix<double, 3, 2> basis_;
};

struct Recorder
{
    explicit Recorder(const char *path) : stream(path)
    {
        const char *interval_text = std::getenv("VINS_RELATIVE_COVARIANCE_INTERVAL_SEC");
        if (interval_text)
        {
            const double requested = std::atof(interval_text);
            if (std::isfinite(requested) && requested >= .1) interval = requested;
        }
        stream << std::setprecision(17);
        stream << "timestamp\treference_timestamp\treference_node\tdt_sec\tvalid\tstatus"
               << "\tgnss_anchors_active\tsolver_usable\tcompute_sec\tparameter_count"
               << "\tresidual_count\tdistance_m\tsigma_translation_rms_m"
               << "\tsigma_rotation_rms_rad\tsigma_along_m\tcross_block_norm"
               << "\tgauge\talgorithm\tapply_loss";
        for (int r = 0; r < 6; ++r)
            for (int c = 0; c < 6; ++c) stream << "\tcov_" << r << c;
        stream << "\n";
        if (!stream) ROS_ERROR("Cannot open relative covariance diagnostics: %s", path);
    }
    std::ofstream stream;
    double interval = 1.0, last_stamp = -1;
};
}

void recordRelativeCovariance(ceres::Problem &original, Estimator &estimator,
                              const ceres::Solver::Summary &summary)
{
    const char *path = std::getenv("VINS_RELATIVE_COVARIANCE_PATH");
    if (!path || !*path) return;
    static Recorder recorder(path);
    const double stamp = rclcpp::Time(estimator.Headers[WINDOW_SIZE].stamp).seconds();
    if (!recorder.stream || (stamp >= recorder.last_stamp &&
        stamp - recorder.last_stamp < recorder.interval)) return;
    recorder.last_stamp = stamp;
    const auto start = std::chrono::steady_clock::now();

    GaugeTiltParameterization gauge(estimator.para_Pose[0]);
    ceres::Problem::Options clone_options;
    clone_options.cost_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
    clone_options.loss_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
    clone_options.local_parameterization_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
    ceres::Problem clone(clone_options);
    std::vector<double *> parameters;
    original.GetParameterBlocks(&parameters);
    for (double *p : parameters)
    {
        auto *local = p == estimator.para_Pose[0] ? &gauge :
            const_cast<ceres::LocalParameterization *>(original.GetParameterization(p));
        clone.AddParameterBlock(p, original.ParameterBlockSize(p), local);
        if (original.IsParameterBlockConstant(p)) clone.SetParameterBlockConstant(p);
    }
    std::vector<ceres::ResidualBlockId> residuals;
    original.GetResidualBlocks(&residuals);
    for (auto id : residuals)
    {
        std::vector<double *> blocks;
        original.GetParameterBlocksForResidualBlock(id, &blocks);
        clone.AddResidualBlock(const_cast<ceres::CostFunction *>(
            original.GetCostFunctionForResidualBlock(id)),
            const_cast<ceres::LossFunction *>(original.GetLossFunctionForResidualBlock(id)), blocks);
    }
    ceres::Covariance::Options options;
    options.algorithm_type = ceres::SPARSE_QR;
    options.num_threads = 1;
    options.apply_loss_function = true;
    ceres::Covariance covariance(options);
    std::vector<const double *> requested = {estimator.para_Pose[0],
        estimator.para_Pose[WINDOW_SIZE - 1], estimator.para_Pose[WINDOW_SIZE]};
    const bool computed = summary.IsSolutionUsable() && covariance.Compute(requested, &clone);
    const double elapsed = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - start).count();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (int ref : {0, WINDOW_SIZE - 1})
    {
        const double *a = estimator.para_Pose[ref], *b = estimator.para_Pose[WINDOW_SIZE];
        const Eigen::Quaterniond qa(a[6], a[3], a[4], a[5]), qb(b[6], b[3], b[4], b[5]);
        const Eigen::Vector3d displacement = Eigen::Map<const Eigen::Vector3d>(b) -
                                            Eigen::Map<const Eigen::Vector3d>(a);
        const int size_a = ref == 0 ? 2 : 6;
        Eigen::Matrix<double, 6, Eigen::Dynamic> lift(6, size_a);
        if (ref == 0) lift = gauge.lift(); else lift.setIdentity();
        Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>
            aa(size_a, size_a), ab(size_a, 6);
        Eigen::Matrix<double, 6, 6, Eigen::RowMajor> bb;
        bool valid = computed && covariance.GetCovarianceBlockInTangentSpace(a, a, aa.data()) &&
            covariance.GetCovarianceBlockInTangentSpace(a, b, ab.data()) &&
            covariance.GetCovarianceBlockInTangentSpace(b, b, bb.data());
        vins_diagnostics::Matrix6 relative = vins_diagnostics::Matrix6::Constant(nan);
        double cross_norm = nan;
        if (valid)
        {
            vins_diagnostics::Matrix12 joint;
            joint.topLeftCorner<6, 6>() = lift * aa * lift.transpose();
            joint.topRightCorner<6, 6>() = lift * ab;
            joint.bottomLeftCorner<6, 6>() = joint.topRightCorner<6, 6>().transpose();
            joint.bottomRightCorner<6, 6>() = bb;
            cross_norm = joint.topRightCorner<6, 6>().norm();
            const auto J = vins_diagnostics::relativeJacobian(qa.toRotationMatrix(),
                                                             qb.toRotationMatrix(), displacement);
            relative = J * joint * J.transpose();
            relative = (.5 * (relative + relative.transpose())).eval();
            Eigen::SelfAdjointEigenSolver<vins_diagnostics::Matrix6> eigen(relative);
            valid = relative.allFinite() && eigen.info() == Eigen::Success &&
                eigen.eigenvalues().minCoeff() >= -1e-8;
            if (!valid) relative.setConstant(nan);
        }
        const Eigen::Vector3d direction = qa.conjugate() * displacement.normalized();
        const double along = valid && displacement.norm() > 1e-6 ? std::sqrt(std::max(0.,
            (direction.transpose() * relative.topLeftCorner<3, 3>() * direction)(0, 0))) : nan;
        recorder.stream << stamp << "\t" << rclcpp::Time(estimator.Headers[ref].stamp).seconds() << "\t" << ref
            << "\t" << stamp - rclcpp::Time(estimator.Headers[ref].stamp).seconds() << "\t" << valid
            << "\t" << (valid ? "ok" : (!computed ? "qr_rank_or_solver_failure" : "invalid_covariance"))
            << "\t" << estimator.gnss_initialization_anchor_active << "\t" << summary.IsSolutionUsable()
            << "\t" << elapsed << "\t" << parameters.size() << "\t" << residuals.size()
            << "\t" << displacement.norm() << "\t" << std::sqrt(relative.topLeftCorner<3, 3>().trace() / 3.)
            << "\t" << std::sqrt(relative.bottomRightCorner<3, 3>().trace() / 3.)
            << "\t" << along << "\t" << cross_norm
            << "\tfirst_position_and_global_yaw_conditioned\tSPARSE_QR\t1";
        for (int r = 0; r < 6; ++r)
            for (int c = 0; c < 6; ++c) recorder.stream << "\t" << relative(r, c);
        recorder.stream << "\n";
    }
    recorder.stream.flush();
}
