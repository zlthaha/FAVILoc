#include "initial_alignment.h"

void solveGyroscopeBias(map<double, ImageFrame> &all_image_frame, Vector3d* Bgs)
{
    Matrix3d A;
    Vector3d b;
    Vector3d delta_bg;
    A.setZero();
    b.setZero();
    map<double, ImageFrame>::iterator frame_i;
    map<double, ImageFrame>::iterator frame_j;
    for (frame_i = all_image_frame.begin(); next(frame_i) != all_image_frame.end(); frame_i++)
    {
        frame_j = next(frame_i);
        MatrixXd tmp_A(3, 3);
        tmp_A.setZero();
        VectorXd tmp_b(3);
        tmp_b.setZero();
        Eigen::Quaterniond q_ij(frame_i->second.R.transpose() * frame_j->second.R);
        tmp_A = frame_j->second.pre_integration->jacobian.template block<3, 3>(O_R, O_BG);
        tmp_b = 2 * (frame_j->second.pre_integration->delta_q.inverse() * q_ij).vec();
        A += tmp_A.transpose() * tmp_A;
        b += tmp_A.transpose() * tmp_b;

    }
    delta_bg = A.ldlt().solve(b);
    ROS_WARN_STREAM("gyroscope bias initial calibration " << delta_bg.transpose());

    for (int i = 0; i <= WINDOW_SIZE; i++)
        Bgs[i] += delta_bg;

    for (frame_i = all_image_frame.begin(); next(frame_i) != all_image_frame.end( ); frame_i++)
    {
        frame_j = next(frame_i);
        frame_j->second.pre_integration->repropagate(Vector3d::Zero(), Bgs[0]);
    }
}


MatrixXd TangentBasis(Vector3d &g0)
{
    Vector3d b, c;
    Vector3d a = g0.normalized();
    Vector3d tmp(0, 0, 1);
    if(a == tmp)
        tmp << 1, 0, 0;
    b = (tmp - a * (a.transpose() * tmp)).normalized();
    c = a.cross(b);
    MatrixXd bc(3, 2);
    bc.block<3, 1>(0, 0) = b;
    bc.block<3, 1>(0, 1) = c;
    return bc;
}

void RefineGravity(map<double, ImageFrame> &all_image_frame, Vector3d &g, VectorXd &x)
{
    Vector3d g0 = g.normalized() * G.norm();
    Vector3d lx, ly;
    //VectorXd x;
    int all_frame_count = all_image_frame.size();
    int n_state = all_frame_count * 3 + 2 + 1;

    MatrixXd A{n_state, n_state};
    A.setZero();
    VectorXd b{n_state};
    b.setZero();

    map<double, ImageFrame>::iterator frame_i;
    map<double, ImageFrame>::iterator frame_j;
    for(int k = 0; k < 4; k++)
    {
        MatrixXd lxly(3, 2);
        lxly = TangentBasis(g0);
        int i = 0;
        for (frame_i = all_image_frame.begin(); next(frame_i) != all_image_frame.end(); frame_i++, i++)
        {
            frame_j = next(frame_i);

            MatrixXd tmp_A(6, 9);
            tmp_A.setZero();
            VectorXd tmp_b(6);
            tmp_b.setZero();

            double dt = frame_j->second.pre_integration->sum_dt;


            tmp_A.block<3, 3>(0, 0) = -dt * Matrix3d::Identity();
            tmp_A.block<3, 2>(0, 6) = frame_i->second.R.transpose() * dt * dt / 2 * Matrix3d::Identity() * lxly;
            tmp_A.block<3, 1>(0, 8) = frame_i->second.R.transpose() * (frame_j->second.T - frame_i->second.T) / 100.0;     
            tmp_b.block<3, 1>(0, 0) = frame_j->second.pre_integration->delta_p + frame_i->second.R.transpose() * frame_j->second.R * TIC[0] - TIC[0] - frame_i->second.R.transpose() * dt * dt / 2 * g0;

            tmp_A.block<3, 3>(3, 0) = -Matrix3d::Identity();
            tmp_A.block<3, 3>(3, 3) = frame_i->second.R.transpose() * frame_j->second.R;
            tmp_A.block<3, 2>(3, 6) = frame_i->second.R.transpose() * dt * Matrix3d::Identity() * lxly;
            tmp_b.block<3, 1>(3, 0) = frame_j->second.pre_integration->delta_v - frame_i->second.R.transpose() * dt * Matrix3d::Identity() * g0;


            Matrix<double, 6, 6> cov_inv = Matrix<double, 6, 6>::Zero();
            //cov.block<6, 6>(0, 0) = IMU_cov[i + 1];
            //MatrixXd cov_inv = cov.inverse();
            cov_inv.setIdentity();

            MatrixXd r_A = tmp_A.transpose() * cov_inv * tmp_A;
            VectorXd r_b = tmp_A.transpose() * cov_inv * tmp_b;

            A.block<6, 6>(i * 3, i * 3) += r_A.topLeftCorner<6, 6>();
            b.segment<6>(i * 3) += r_b.head<6>();

            A.bottomRightCorner<3, 3>() += r_A.bottomRightCorner<3, 3>();
            b.tail<3>() += r_b.tail<3>();

            A.block<6, 3>(i * 3, n_state - 3) += r_A.topRightCorner<6, 3>();
            A.block<3, 6>(n_state - 3, i * 3) += r_A.bottomLeftCorner<3, 6>();
        }
            A = A * 1000.0;
            b = b * 1000.0;
            x = A.ldlt().solve(b);
            VectorXd dg = x.segment<2>(n_state - 3);
            g0 = (g0 + lxly * dg).normalized() * G.norm();
            //double s = x(n_state - 1);
    }   
    g = g0;
}

bool LinearAlignment(map<double, ImageFrame> &all_image_frame, Vector3d &g, VectorXd &x)
{
    int all_frame_count = all_image_frame.size();
    int n_state = all_frame_count * 3 + 3 + 1;

    MatrixXd A{n_state, n_state};
    A.setZero();
    VectorXd b{n_state};
    b.setZero();

    map<double, ImageFrame>::iterator frame_i;
    map<double, ImageFrame>::iterator frame_j;
    int i = 0;
    for (frame_i = all_image_frame.begin(); next(frame_i) != all_image_frame.end(); frame_i++, i++)
    {
        frame_j = next(frame_i);

        MatrixXd tmp_A(6, 10);
        tmp_A.setZero();
        VectorXd tmp_b(6);
        tmp_b.setZero();

        double dt = frame_j->second.pre_integration->sum_dt;

        tmp_A.block<3, 3>(0, 0) = -dt * Matrix3d::Identity();
        tmp_A.block<3, 3>(0, 6) = frame_i->second.R.transpose() * dt * dt / 2 * Matrix3d::Identity();
        tmp_A.block<3, 1>(0, 9) = frame_i->second.R.transpose() * (frame_j->second.T - frame_i->second.T) / 100.0;     
        tmp_b.block<3, 1>(0, 0) = frame_j->second.pre_integration->delta_p + frame_i->second.R.transpose() * frame_j->second.R * TIC[0] - TIC[0];
        //cout << "delta_p   " << frame_j->second.pre_integration->delta_p.transpose() << endl;
        tmp_A.block<3, 3>(3, 0) = -Matrix3d::Identity();
        tmp_A.block<3, 3>(3, 3) = frame_i->second.R.transpose() * frame_j->second.R;
        tmp_A.block<3, 3>(3, 6) = frame_i->second.R.transpose() * dt * Matrix3d::Identity();
        tmp_b.block<3, 1>(3, 0) = frame_j->second.pre_integration->delta_v;
        //cout << "delta_v   " << frame_j->second.pre_integration->delta_v.transpose() << endl;

        Matrix<double, 6, 6> cov_inv = Matrix<double, 6, 6>::Zero();
        //cov.block<6, 6>(0, 0) = IMU_cov[i + 1];
        //MatrixXd cov_inv = cov.inverse();
        cov_inv.setIdentity();

        MatrixXd r_A = tmp_A.transpose() * cov_inv * tmp_A;
        VectorXd r_b = tmp_A.transpose() * cov_inv * tmp_b;

        A.block<6, 6>(i * 3, i * 3) += r_A.topLeftCorner<6, 6>();
        b.segment<6>(i * 3) += r_b.head<6>();

        A.bottomRightCorner<4, 4>() += r_A.bottomRightCorner<4, 4>();
        b.tail<4>() += r_b.tail<4>();

        A.block<6, 4>(i * 3, n_state - 4) += r_A.topRightCorner<6, 4>();
        A.block<4, 6>(n_state - 4, i * 3) += r_A.bottomLeftCorner<4, 6>();
    }
    A = A * 1000.0;
    b = b * 1000.0;
    x = A.ldlt().solve(b);
    double s = x(n_state - 1) / 100.0;
    ROS_DEBUG("estimated scale: %f", s);
    g = x.segment<3>(n_state - 4);
    ROS_DEBUG_STREAM(" result g     " << g.norm() << " " << g.transpose());
    if(fabs(g.norm() - G.norm()) > 1.0 || s < 0)
    {
        return false;
    }

    RefineGravity(all_image_frame, g, x);
    s = (x.tail<1>())(0) / 100.0;
    (x.tail<1>())(0) = s;
    ROS_DEBUG_STREAM(" refine     " << g.norm() << " " << g.transpose());
    if(s < 0.0 )
        return false;   
    else
        return true;
}

bool VisualIMUAlignment(map<double, ImageFrame> &all_image_frame, Vector3d* Bgs, Vector3d &g, VectorXd &x)
{
    solveGyroscopeBias(all_image_frame, Bgs);

    if(LinearAlignment(all_image_frame, g, x))
        return true;
    else 
        return false;
}

namespace
{
bool LinearAlignmentWithKnownScale(map<double, ImageFrame> &all_image_frame,
                                   Vector3d &g, double scale, VectorXd &x)
{
    if (!std::isfinite(scale) || scale <= 0.0)
        return false;

    const int all_frame_count = static_cast<int>(all_image_frame.size());
    if (all_frame_count < 2)
        return false;

    // Unknowns are all frame velocities followed by gravity.  The monocular
    // translation scale is deliberately removed from this solve.
    const int n_state = all_frame_count * 3 + 3;
    MatrixXd A(n_state, n_state);
    VectorXd b(n_state);
    A.setZero();
    b.setZero();

    map<double, ImageFrame>::iterator frame_i;
    map<double, ImageFrame>::iterator frame_j;
    int i = 0;
    for (frame_i = all_image_frame.begin(); next(frame_i) != all_image_frame.end();
         frame_i++, i++)
    {
        frame_j = next(frame_i);
        const double dt = frame_j->second.pre_integration->sum_dt;
        if (!std::isfinite(dt) || dt <= 1e-6)
            return false;

        MatrixXd tmp_A(6, 9);
        VectorXd tmp_b(6);
        tmp_A.setZero();
        tmp_b.setZero();

        tmp_A.block<3, 3>(0, 0) = -dt * Matrix3d::Identity();
        tmp_A.block<3, 3>(0, 6) =
            frame_i->second.R.transpose() * dt * dt / 2.0 * Matrix3d::Identity();
        tmp_b.head<3>() =
            frame_j->second.pre_integration->delta_p +
            frame_i->second.R.transpose() * frame_j->second.R * TIC[0] - TIC[0] -
            frame_i->second.R.transpose() *
                (frame_j->second.T - frame_i->second.T) * scale;

        tmp_A.block<3, 3>(3, 0) = -Matrix3d::Identity();
        tmp_A.block<3, 3>(3, 3) = frame_i->second.R.transpose() * frame_j->second.R;
        tmp_A.block<3, 3>(3, 6) =
            frame_i->second.R.transpose() * dt * Matrix3d::Identity();
        tmp_b.tail<3>() = frame_j->second.pre_integration->delta_v;

        const Matrix<double, 6, 6> cov_inv = Matrix<double, 6, 6>::Identity();
        const MatrixXd r_A = tmp_A.transpose() * cov_inv * tmp_A;
        const VectorXd r_b = tmp_A.transpose() * cov_inv * tmp_b;
        A.block<6, 6>(i * 3, i * 3) += r_A.topLeftCorner<6, 6>();
        b.segment<6>(i * 3) += r_b.head<6>();
        A.bottomRightCorner<3, 3>() += r_A.bottomRightCorner<3, 3>();
        b.tail<3>() += r_b.tail<3>();
        A.block<6, 3>(i * 3, n_state - 3) += r_A.topRightCorner<6, 3>();
        A.block<3, 6>(n_state - 3, i * 3) += r_A.bottomLeftCorner<3, 6>();
    }

    A *= 1000.0;
    b *= 1000.0;
    x = A.ldlt().solve(b);
    if (!x.allFinite())
        return false;
    g = x.tail<3>();
    if (std::abs(g.norm() - G.norm()) > 1.0)
        return false;

    // Refine gravity on its two-dimensional tangent plane while keeping the
    // GNSS scale fixed. This is the fixed-scale counterpart of RefineGravity.
    Vector3d g0 = g.normalized() * G.norm();
    for (int iteration = 0; iteration < 4; ++iteration)
    {
        const MatrixXd lxly = TangentBasis(g0);
        const int refined_state = all_frame_count * 3 + 2;
        MatrixXd refined_A(refined_state, refined_state);
        VectorXd refined_b(refined_state);
        refined_A.setZero();
        refined_b.setZero();
        int k = 0;
        for (frame_i = all_image_frame.begin();
             next(frame_i) != all_image_frame.end(); frame_i++, k++)
        {
            frame_j = next(frame_i);
            const double dt = frame_j->second.pre_integration->sum_dt;
            MatrixXd tmp_A(6, 8);
            VectorXd tmp_b(6);
            tmp_A.setZero();
            tmp_b.setZero();
            tmp_A.block<3, 3>(0, 0) = -dt * Matrix3d::Identity();
            tmp_A.block<3, 2>(0, 6) =
                frame_i->second.R.transpose() * dt * dt / 2.0 * lxly;
            tmp_b.head<3>() =
                frame_j->second.pre_integration->delta_p +
                frame_i->second.R.transpose() * frame_j->second.R * TIC[0] - TIC[0] -
                frame_i->second.R.transpose() *
                    (frame_j->second.T - frame_i->second.T) * scale -
                frame_i->second.R.transpose() * dt * dt / 2.0 * g0;

            tmp_A.block<3, 3>(3, 0) = -Matrix3d::Identity();
            tmp_A.block<3, 3>(3, 3) =
                frame_i->second.R.transpose() * frame_j->second.R;
            tmp_A.block<3, 2>(3, 6) =
                frame_i->second.R.transpose() * dt * lxly;
            tmp_b.tail<3>() =
                frame_j->second.pre_integration->delta_v -
                frame_i->second.R.transpose() * dt * g0;

            const Matrix<double, 6, 6> cov_inv = Matrix<double, 6, 6>::Identity();
            const MatrixXd r_A = tmp_A.transpose() * cov_inv * tmp_A;
            const VectorXd r_b = tmp_A.transpose() * cov_inv * tmp_b;
            refined_A.block<6, 6>(k * 3, k * 3) += r_A.topLeftCorner<6, 6>();
            refined_b.segment<6>(k * 3) += r_b.head<6>();
            refined_A.bottomRightCorner<2, 2>() += r_A.bottomRightCorner<2, 2>();
            refined_b.tail<2>() += r_b.tail<2>();
            refined_A.block<6, 2>(k * 3, refined_state - 2) +=
                r_A.topRightCorner<6, 2>();
            refined_A.block<2, 6>(refined_state - 2, k * 3) +=
                r_A.bottomLeftCorner<2, 6>();
        }
        refined_A *= 1000.0;
        refined_b *= 1000.0;
        const VectorXd refined_x = refined_A.ldlt().solve(refined_b);
        if (!refined_x.allFinite())
            return false;
        g0 = (g0 + lxly * refined_x.tail<2>()).normalized() * G.norm();
        x.head(all_frame_count * 3) = refined_x.head(all_frame_count * 3);
    }

    g = g0;
    // Keep the historical x layout: velocities, gravity, and scale.
    VectorXd result(all_frame_count * 3 + 4);
    result.setZero();
    result.head(all_frame_count * 3) = x.head(all_frame_count * 3);
    result.segment<3>(all_frame_count * 3) = g;
    result(all_frame_count * 3 + 3) = scale;
    x = result;
    return true;
}
}

bool VisualIMUAlignmentWithKnownScale(map<double, ImageFrame> &all_image_frame,
                                      Vector3d* Bgs, Vector3d &g,
                                      double scale, VectorXd &x)
{
    solveGyroscopeBias(all_image_frame, Bgs);
    return LinearAlignmentWithKnownScale(all_image_frame, g, scale, x);
}
