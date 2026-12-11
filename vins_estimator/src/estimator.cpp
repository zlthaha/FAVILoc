#include "estimator.h"

// Defined by estimator_node.cpp.  Failure resets happen inside Estimator,
// while the ROS publisher lives in the node wrapper.
extern void publishVinsRestartEvent(const char *reason);

#include <cmath>
#include <algorithm>
#include <limits>
#include <numeric>
#include "utility/optimization_diagnostics.h"
#include "utility/relative_covariance_diagnostics.h"

namespace
{
double featureDistanceWeight(double estimated_depth)
{
    if (!USE_FAR_WEIGHTING || !std::isfinite(estimated_depth) ||
        estimated_depth <= 0.0 || FAR_THRESHOLD <= 0.0)
    {
        return 1.0;
    }
    const double inverse_depth = 1.0 / estimated_depth;
    return inverse_depth < FAR_THRESHOLD ? FAR_THRESHOLD / inverse_depth : 1.0;
}

// End of estimator implementation.
class GnssInitializationPositionFactor final
    : public ceres::SizedCostFunction<2, SIZE_POSE>
{
  public:
    GnssInitializationPositionFactor(const Eigen::Vector2d &target,
                                     double sigma_m)
        : target_(target), inv_sigma_(1.0 / std::max(0.5, sigma_m)) {}

    bool Evaluate(double const *const *parameters, double *residuals,
                  double **jacobians) const override
    {
        residuals[0] = (parameters[0][0] - target_.x()) * inv_sigma_;
        residuals[1] = (parameters[0][1] - target_.y()) * inv_sigma_;
        if (jacobians && jacobians[0])
        {
            Eigen::Map<Eigen::Matrix<double, 2, SIZE_POSE, Eigen::RowMajor>> J(
                jacobians[0]);
            J.setZero();
            J(0, 0) = inv_sigma_;
            J(1, 1) = inv_sigma_;
        }
        return true;
    }

  private:
    Eigen::Vector2d target_;
    double inv_sigma_;
};
}

Estimator::Estimator(): f_manager{Rs}
{
    ROS_INFO("init begins");
    first_opt = true;
    clearState();
}

void Estimator::setParameter()
{
    for (int i = 0; i < NUM_OF_CAM; i++)
    {
        tic[i] = TIC[i];
        ric[i] = RIC[i];
    }
    f_manager.setRic(ric);
    ProjectionFactor::sqrt_info = FOCAL_LENGTH / 1.5 * Matrix2d::Identity();
    ProjectionTdFactor::sqrt_info = FOCAL_LENGTH / 1.5 * Matrix2d::Identity();
    td = TD;
}

void Estimator::clearState()
{
    for (int i = 0; i < WINDOW_SIZE + 1; i++)
    {
        Rs[i].setIdentity();
        Ps[i].setZero();
        Vs[i].setZero();
        Bas[i].setZero();
        Bgs[i].setZero();
        dt_buf[i].clear();
        linear_acceleration_buf[i].clear();
        angular_velocity_buf[i].clear();

        if (pre_integrations[i] != nullptr)
            delete pre_integrations[i];
        pre_integrations[i] = nullptr;
    }

    for (int i = 0; i < NUM_OF_CAM; i++)
    {
        tic[i] = Vector3d::Zero();
        ric[i] = Matrix3d::Identity();
    }

    for (auto &it : all_image_frame)
    {
        if (it.second.pre_integration != nullptr)
        {
            delete it.second.pre_integration;
            it.second.pre_integration = nullptr;
        }
    }

    solver_flag = INITIAL;
    first_imu = false,
    sum_of_back = 0;
    sum_of_front = 0;
    frame_count = 0;
    solver_flag = INITIAL;
    initial_timestamp = 0;
    all_image_frame.clear();
    {
        std::lock_guard<std::mutex> lock(gnss_initialization_mutex);
        gnss_initialization_observations.clear();
    }
    gnss_initialization_anchors.clear();
    gnss_initialization_anchor_active = false;
    gnss_initialization_anchor_optimizations_remaining = 0;
    td = TD;


    if (tmp_pre_integration != nullptr)
        delete tmp_pre_integration;
    if (last_marginalization_info != nullptr)
        delete last_marginalization_info;

    tmp_pre_integration = nullptr;
    last_marginalization_info = nullptr;
    last_marginalization_parameter_blocks.clear();

    f_manager.clearState();

    failure_occur = 0;
    first_opt = true;
    epoch_reset_occurred = false;
}

void Estimator::addGnssObservation(double stamp, double longitude_deg,
                                   double latitude_deg, double altitude_m,
                                   double position_sigma_m)
{
    if (!std::isfinite(stamp) || !std::isfinite(longitude_deg) ||
        !std::isfinite(latitude_deg) || !std::isfinite(altitude_m) ||
        longitude_deg < -180.0 || longitude_deg > 180.0 ||
        latitude_deg < -90.0 || latitude_deg > 90.0)
        return;

    std::lock_guard<std::mutex> lock(gnss_initialization_mutex);
    for (const GnssInitializationObservation& existing :
         gnss_initialization_observations)
    {
        if (std::abs(existing.stamp - stamp) < 1e-6)
            return;
    }
    gnss_initialization_observations.push_back(
        {stamp, longitude_deg, latitude_deg, altitude_m,
         std::isfinite(position_sigma_m) ? position_sigma_m : 0.0});
    if (gnss_initialization_observations.size() > 2000)
        gnss_initialization_observations.erase(
            gnss_initialization_observations.begin());
}

bool Estimator::consumeEpochReset()
{
    const bool reset = epoch_reset_occurred;
    epoch_reset_occurred = false;
    return reset;
}

void Estimator::processIMU(double dt, const Vector3d &linear_acceleration, const Vector3d &angular_velocity)
{
    if (!first_imu)
    {
        first_imu = true;
        acc_0 = linear_acceleration;
        gyr_0 = angular_velocity;
    }

    if (!pre_integrations[frame_count])
    {
        pre_integrations[frame_count] = new IntegrationBase{acc_0, gyr_0, Bas[frame_count], Bgs[frame_count]};
    }
    if (frame_count != 0)
    {
        pre_integrations[frame_count]->push_back(dt, linear_acceleration, angular_velocity);
        //if(solver_flag != NON_LINEAR)
            tmp_pre_integration->push_back(dt, linear_acceleration, angular_velocity);

        dt_buf[frame_count].push_back(dt);
        linear_acceleration_buf[frame_count].push_back(linear_acceleration);
        angular_velocity_buf[frame_count].push_back(angular_velocity);

        int j = frame_count;         
        Vector3d un_acc_0 = Rs[j] * (acc_0 - Bas[j]) - g;
        Vector3d un_gyr = 0.5 * (gyr_0 + angular_velocity) - Bgs[j];
        Rs[j] *= Utility::deltaQ(un_gyr * dt).toRotationMatrix();
        Vector3d un_acc_1 = Rs[j] * (linear_acceleration - Bas[j]) - g;
        Vector3d un_acc = 0.5 * (un_acc_0 + un_acc_1);
        Ps[j] += dt * Vs[j] + 0.5 * dt * dt * un_acc;
        Vs[j] += dt * un_acc;
    }
    acc_0 = linear_acceleration;
    gyr_0 = angular_velocity;
}

void Estimator::processImage(const map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> &image, const std_msgs::Header &header)
{
    ROS_DEBUG("new image coming ------------------------------------------");
    ROS_DEBUG("Adding feature points %lu", image.size());
    if (f_manager.addFeatureCheckParallax(frame_count, image, td))
        marginalization_flag = MARGIN_OLD;
    else
        marginalization_flag = MARGIN_SECOND_NEW;

    ROS_DEBUG("this frame is--------------------%s", marginalization_flag ? "reject" : "accept");
    ROS_DEBUG("%s", marginalization_flag ? "Non-keyframe" : "Keyframe");
    ROS_DEBUG("Solving %d", frame_count);
    ROS_DEBUG("number of feature: %d", f_manager.getFeatureCount());
    Headers[frame_count] = header;

    ImageFrame imageframe(image, rclcpp::Time(header.stamp).seconds());
    imageframe.pre_integration = tmp_pre_integration;
    all_image_frame.insert(make_pair(rclcpp::Time(header.stamp).seconds(), imageframe));
    tmp_pre_integration = new IntegrationBase{acc_0, gyr_0, Bas[frame_count], Bgs[frame_count]};

    if(ESTIMATE_EXTRINSIC == 2)
    {
        ROS_INFO("calibrating extrinsic param, rotation movement is needed");
        if (frame_count != 0)
        {
            vector<pair<Vector3d, Vector3d>> corres = f_manager.getCorresponding(frame_count - 1, frame_count);
            Matrix3d calib_ric;
            if (initial_ex_rotation.CalibrationExRotation(corres, pre_integrations[frame_count]->delta_q, calib_ric))
            {
                ROS_WARN("initial extrinsic rotation calib success");
                ROS_WARN_STREAM("initial extrinsic rotation: " << endl << calib_ric);
                ric[0] = calib_ric;
                RIC[0] = calib_ric;
                ESTIMATE_EXTRINSIC = 1;
            }
        }
    }

    if (solver_flag == INITIAL)
    {
        if (frame_count == WINDOW_SIZE)
        {
            bool result = false;
            if( ESTIMATE_EXTRINSIC != 2 && (rclcpp::Time(header.stamp).seconds() - initial_timestamp) > 0.1)
            {
               result = initialStructure();
               initial_timestamp = rclcpp::Time(header.stamp).seconds();
            }
            if(result)
            {
                solver_flag = NON_LINEAR;
                solveOdometry();
                slideWindow();
                f_manager.removeFailures();
                ROS_INFO("Initialization finish!");
                last_R = Rs[WINDOW_SIZE];
                last_P = Ps[WINDOW_SIZE];
                last_R0 = Rs[0];
                last_P0 = Ps[0];
                
            }
            else
                slideWindow();
        }
        else
            frame_count++;
    }
    else
    {
        TicToc t_solve;
        solveOdometry();
        ROS_DEBUG("solver costs: %fms", t_solve.toc());

        if (failureDetection())
        {
            ROS_WARN("failure detection!");
            failure_occur = 1;
            clearState();
            setParameter();
            epoch_reset_occurred = true;
            ROS_WARN("system reboot!");
            publishVinsRestartEvent("failure detection");
            return;
        }

        TicToc t_margin;
        slideWindow();
        f_manager.removeFailures();
        ROS_DEBUG("marginalization costs: %fms", t_margin.toc());
        // prepare output of VINS
        key_poses.clear();
        for (int i = 0; i <= WINDOW_SIZE; i++)
            key_poses.push_back(Ps[i]);

        last_R = Rs[WINDOW_SIZE];
        last_P = Ps[WINDOW_SIZE];
        last_R0 = Rs[0];
        last_P0 = Ps[0];
    }
}

bool Estimator::initialStructure()
{
    TicToc t_sfm;
    //check imu observibility
    {
        map<double, ImageFrame>::iterator frame_it;
        Vector3d sum_g;
        for (frame_it = all_image_frame.begin(), frame_it++; frame_it != all_image_frame.end(); frame_it++)
        {
            double dt = frame_it->second.pre_integration->sum_dt;
            Vector3d tmp_g = frame_it->second.pre_integration->delta_v / dt;
            sum_g += tmp_g;
        }
        Vector3d aver_g;
        aver_g = sum_g * 1.0 / ((int)all_image_frame.size() - 1);
        double var = 0;
        for (frame_it = all_image_frame.begin(), frame_it++; frame_it != all_image_frame.end(); frame_it++)
        {
            double dt = frame_it->second.pre_integration->sum_dt;
            Vector3d tmp_g = frame_it->second.pre_integration->delta_v / dt;
            var += (tmp_g - aver_g).transpose() * (tmp_g - aver_g);
            //cout << "frame g " << tmp_g.transpose() << endl;
        }
        var = sqrt(var / ((int)all_image_frame.size() - 1));
        //ROS_WARN("IMU variation %f!", var);
        if(var < 0.25)
        {
            ROS_INFO("IMU excitation not enouth!");
            //return false;
        }
    }
    // global sfm
    Quaterniond Q[frame_count + 1];
    Vector3d T[frame_count + 1];
    map<int, Vector3d> sfm_tracked_points;
    vector<SFMFeature> sfm_f;
    for (auto &it_per_id : f_manager.feature)
    {
        int imu_j = it_per_id.start_frame - 1;
        SFMFeature tmp_feature;
        tmp_feature.state = false;
        tmp_feature.id = it_per_id.feature_id;
        for (auto &it_per_frame : it_per_id.feature_per_frame)
        {
            imu_j++;
            Vector3d pts_j = it_per_frame.point;
            tmp_feature.observation.push_back(make_pair(imu_j, Eigen::Vector2d{pts_j.x(), pts_j.y()}));
        }
        sfm_f.push_back(tmp_feature);
    } 
    Matrix3d relative_R;
    Vector3d relative_T;
    int l;
    if (!relativePose(relative_R, relative_T, l))
    {
        ROS_INFO("Not enough features or parallax; Move device around");
        return false;
    }
    GlobalSFM sfm;
    if(!sfm.construct(frame_count + 1, Q, T, l,
              relative_R, relative_T,
              sfm_f, sfm_tracked_points))
    {
        ROS_DEBUG("global SFM failed!");
        marginalization_flag = MARGIN_OLD;
        return false;
    }

    //solve pnp for all frame
    map<double, ImageFrame>::iterator frame_it;
    map<int, Vector3d>::iterator it;
    frame_it = all_image_frame.begin( );
    for (int i = 0; frame_it != all_image_frame.end( ); frame_it++)
    {
        // provide initial guess
        cv::Mat r, rvec, t, D, tmp_r;
        if((frame_it->first) == rclcpp::Time(Headers[i].stamp).seconds())
        {
            frame_it->second.is_key_frame = true;
            frame_it->second.R = Q[i].toRotationMatrix() * RIC[0].transpose();
            frame_it->second.T = T[i];
            i++;
            continue;
        }
        if((frame_it->first) > rclcpp::Time(Headers[i].stamp).seconds())
        {
            i++;
        }
        Matrix3d R_inital = (Q[i].inverse()).toRotationMatrix();
        Vector3d P_inital = - R_inital * T[i];
        cv::eigen2cv(R_inital, tmp_r);
        cv::Rodrigues(tmp_r, rvec);
        cv::eigen2cv(P_inital, t);

        frame_it->second.is_key_frame = false;
        vector<cv::Point3f> pts_3_vector;
        vector<cv::Point2f> pts_2_vector;
        for (auto &id_pts : frame_it->second.points)
        {
            int feature_id = id_pts.first;
            for (auto &i_p : id_pts.second)
            {
                it = sfm_tracked_points.find(feature_id);
                if(it != sfm_tracked_points.end())
                {
                    Vector3d world_pts = it->second;
                    cv::Point3f pts_3(world_pts(0), world_pts(1), world_pts(2));
                    pts_3_vector.push_back(pts_3);
                    Vector2d img_pts = i_p.second.head<2>();
                    cv::Point2f pts_2(img_pts(0), img_pts(1));
                    pts_2_vector.push_back(pts_2);
                }
            }
        }
        cv::Mat K = (cv::Mat_<double>(3, 3) << 1, 0, 0, 0, 1, 0, 0, 0, 1);     
        if(pts_3_vector.size() < 6)
        {
            cout << "pts_3_vector size " << pts_3_vector.size() << endl;
            ROS_DEBUG("Not enough points for solve pnp !");
            return false;
        }
        if (! cv::solvePnP(pts_3_vector, pts_2_vector, K, D, rvec, t, 1))
        {
            ROS_DEBUG("solve pnp fail!");
            return false;
        }
        cv::Rodrigues(rvec, r);
        MatrixXd R_pnp,tmp_R_pnp;
        cv::cv2eigen(r, tmp_R_pnp);
        R_pnp = tmp_R_pnp.transpose();
        MatrixXd T_pnp;
        cv::cv2eigen(t, T_pnp);
        T_pnp = R_pnp * (-T_pnp);
        frame_it->second.R = R_pnp * RIC[0].transpose();
        frame_it->second.T = T_pnp;
    }
    const bool aligned = INITIALIZATION_MODE == "legacy"
                             ? visualInitialAlign()
                             : visualInitialAlignGnss();
    if (aligned)
        return true;
    else
    {
        ROS_INFO("misalign visual structure with IMU");
        return false;
    }

}

bool Estimator::visualInitialAlign()
{
    TicToc t_g;
    VectorXd x;
    if (!VisualIMUAlignment(all_image_frame, Bgs, g, x))
    {
        ROS_DEBUG("solve g failed!");
        return false;
    }

    for (int i = 0; i <= frame_count; ++i)
    {
        ImageFrame &frame = all_image_frame[rclcpp::Time(Headers[i].stamp).seconds()];
        Ps[i] = frame.T;
        Rs[i] = frame.R;
        frame.is_key_frame = true;
    }

    VectorXd dep = f_manager.getDepthVector();
    for (int i = 0; i < dep.size(); ++i)
        dep[i] = -1;
    f_manager.clearDepth(dep);

    Vector3d tic_tmp[NUM_OF_CAM];
    for (int i = 0; i < NUM_OF_CAM; ++i)
        tic_tmp[i].setZero();
    ric[0] = RIC[0];
    f_manager.setRic(ric);
    f_manager.triangulate(Ps, &tic_tmp[0], &RIC[0]);

    const double scale = x.tail<1>()(0);
    for (int i = 0; i <= WINDOW_SIZE; ++i)
        pre_integrations[i]->repropagate(Vector3d::Zero(), Bgs[i]);
    for (int i = frame_count; i >= 0; --i)
        Ps[i] = scale * Ps[i] - Rs[i] * TIC[0] -
                (scale * Ps[0] - Rs[0] * TIC[0]);

    int velocity_index = -1;
    for (auto &entry : all_image_frame)
    {
        if (entry.second.is_key_frame)
        {
            ++velocity_index;
            Vs[velocity_index] =
                entry.second.R * x.segment<3>(velocity_index * 3);
        }
    }
    for (auto &feature : f_manager.feature)
    {
        feature.used_num = feature.feature_per_frame.size();
        if (feature.used_num >= 2 && feature.start_frame < WINDOW_SIZE - 2)
            feature.estimated_depth *= scale;
    }

    Matrix3d rotation = Utility::g2R(g);
    const double yaw = Utility::R2ypr(rotation * Rs[0]).x();
    rotation = Utility::ypr2R(Eigen::Vector3d{-yaw, 0, 0}) * rotation;
    g = rotation * g;
    for (int i = 0; i <= frame_count; ++i)
    {
        Ps[i] = rotation * Ps[i];
        Rs[i] = rotation * Rs[i];
        Vs[i] = rotation * Vs[i];
    }
    ROS_INFO("Legacy VIO visual-inertial initialization accepted: scale=%.6f",
             scale);
    return true;
}

bool Estimator::visualInitialAlignGnss()
{
    std::vector<GnssInitializationObservation> observations;
    {
        std::lock_guard<std::mutex> lock(gnss_initialization_mutex);
        observations = gnss_initialization_observations;
    }

    struct MatchedGnssPose
    {
        int frame_index;
        size_t observation_index;
        double stamp;
        Vector3d enu;
    };
    std::vector<MatchedGnssPose> matched;
    std::vector<bool> used(observations.size(), false);
    for (int frame_index = 0; frame_index <= frame_count; ++frame_index)
    {
        const double frame_stamp = rclcpp::Time(Headers[frame_index].stamp).seconds();
        int best = -1;
        double best_dt = GNSS_INIT_ASSOCIATION_TOLERANCE_SEC;
        for (size_t j = 0; j < observations.size(); ++j)
        {
            if (used[j]) continue;
            if (observations[j].position_sigma_m > GNSS_INIT_MAX_POSITION_SIGMA_M)
                continue;
            const double dt = std::abs(observations[j].stamp - frame_stamp);
            if (dt <= best_dt)
            {
                best = static_cast<int>(j);
                best_dt = dt;
            }
        }
        if (best >= 0)
        {
            used[best] = true;
            matched.push_back({frame_index, static_cast<size_t>(best),
                               observations[best].stamp, Vector3d::Zero()});
        }
    }

    if (matched.size() < static_cast<size_t>(GNSS_INIT_MIN_SAMPLES))
    {
        ROS_INFO("GNSS initialization waiting for %d associated samples (got %zu)",
                 GNSS_INIT_MIN_SAMPLES,
                 matched.size());
        return false;
    }

    // Keep the ENU datum fixed at the first accepted GNSS sample of the
    // epoch, rather than moving it with the current VIO initialization window.
    // This makes the initialized VIO frame consistent with the GNSS/map origin.
    const GnssInitializationObservation &origin = observations.front();
    const double lon0 = origin.longitude_deg * M_PI / 180.0;
    const double lat0 = origin.latitude_deg * M_PI / 180.0;
    constexpr double kEarthRadiusM = 6378137.0;
    for (MatchedGnssPose &match : matched)
    {
        const GnssInitializationObservation &observation =
            observations[match.observation_index];
        const double lon = observation.longitude_deg * M_PI / 180.0;
        const double lat = observation.latitude_deg * M_PI / 180.0;
        match.enu = Vector3d(
            (lon - lon0) * std::cos(lat0) * kEarthRadiusM,
            (lat - lat0) * kEarthRadiusM,
            observation.altitude_m - origin.altitude_m);
    }

    // The vector above is indexed by matched order, while the raw GNSS buffer
    // may contain samples outside this initialization window. Re-associate
    // each match by timestamp to avoid depending on buffer ordering.
    for (MatchedGnssPose &match : matched)
    {
        const GnssInitializationObservation *best_observation = nullptr;
        double best_dt = std::numeric_limits<double>::infinity();
        for (const GnssInitializationObservation &observation : observations)
        {
            const double dt = std::abs(observation.stamp - match.stamp);
            if (dt < best_dt)
            {
                best_dt = dt;
                best_observation = &observation;
            }
        }
        if (!best_observation)
            return false;
        const double lon = best_observation->longitude_deg * M_PI / 180.0;
        const double lat = best_observation->latitude_deg * M_PI / 180.0;
        match.enu = Vector3d(
            (lon - lon0) * std::cos(lat0) * kEarthRadiusM,
            (lat - lat0) * kEarthRadiusM,
            best_observation->altitude_m - origin.altitude_m);
    }
    for (size_t i = 1; i < matched.size(); ++i)
    {
        const double dt = matched[i].stamp - matched[i - 1].stamp;
        if (dt > 1e-3 &&
            (matched[i].enu - matched[i - 1].enu).norm() / dt >
                GNSS_INIT_MAX_SPEED_MPS)
        {
            ROS_WARN("GNSS initialization rejected a position jump (speed %.2f m/s)",
                     (matched[i].enu - matched[i - 1].enu).norm() / dt);
            return false;
        }
    }

    double map_baseline = 0.0;
    for (size_t i = 0; i < matched.size(); ++i)
        for (size_t j = i + 1; j < matched.size(); ++j)
            map_baseline = std::max(
                map_baseline, (matched[i].enu.head<2>() -
                               matched[j].enu.head<2>()).norm());
    if (map_baseline < GNSS_INIT_MIN_BASELINE_M)
    {
        ROS_INFO("GNSS initialization waiting for horizontal baseline >= %.2f m (got %.3f m)",
                 GNSS_INIT_MIN_BASELINE_M, map_baseline);
        return false;
    }

    // Estimate metric scale from robust pairwise GNSS/VIO distances before
    // solving gravity. This prevents the monocular VIO scale from becoming a
    // hidden free variable in the IMU alignment.
    std::vector<double> scale_candidates;
    for (size_t i = 0; i < matched.size(); ++i)
    {
        const Vector3d vio_i = all_image_frame[rclcpp::Time(Headers[matched[i].frame_index].stamp).seconds()].T;
        for (size_t j = i + 1; j < matched.size(); ++j)
        {
            const double dt = matched[j].stamp - matched[i].stamp;
            const double gnss_distance = (matched[j].enu - matched[i].enu).norm();
            const double vio_distance =
                (all_image_frame[rclcpp::Time(Headers[matched[j].frame_index].stamp).seconds()].T -
                 vio_i).norm();
            if (dt < 0.15 || gnss_distance < 2.0 || vio_distance < 1e-4)
                continue;
            const double candidate = gnss_distance / vio_distance;
            if (std::isfinite(candidate) && candidate > 1e-5 && candidate < 1e5)
                scale_candidates.push_back(candidate);
        }
    }
    if (scale_candidates.size() < 3)
    {
        ROS_INFO("GNSS initialization waiting for valid scale pairs (got %zu)",
                 scale_candidates.size());
        return false;
    }
    std::sort(scale_candidates.begin(), scale_candidates.end());
    const double gnss_scale = scale_candidates[scale_candidates.size() / 2];
    if (!std::isfinite(gnss_scale) || gnss_scale <= 0.0)
        return false;

    VectorXd x;
    if (!VisualIMUAlignmentWithKnownScale(all_image_frame, Bgs, g,
                                          gnss_scale, x))
    {
        ROS_INFO("GNSS fixed-scale IMU alignment failed");
        return false;
    }

    for (int i = 0; i <= frame_count; ++i)
    {
        const ImageFrame &frame = all_image_frame[rclcpp::Time(Headers[i].stamp).seconds()];
        Ps[i] = frame.T;
        Rs[i] = frame.R;
        all_image_frame[rclcpp::Time(Headers[i].stamp).seconds()].is_key_frame = true;
    }

    VectorXd dep = f_manager.getDepthVector();
    for (int i = 0; i < dep.size(); ++i)
        dep[i] = -1;
    f_manager.clearDepth(dep);
    Vector3d tic_tmp[NUM_OF_CAM];
    for (int i = 0; i < NUM_OF_CAM; ++i)
        tic_tmp[i].setZero();
    f_manager.triangulate(Ps, &(tic_tmp[0]), &(RIC[0]));

    for (int i = 0; i < WINDOW_SIZE + 1; ++i)
        pre_integrations[i]->repropagate(Vector3d::Zero(), Bgs[i]);
    for (int i = frame_count; i >= 0; --i)
        Ps[i] = x(x.size() - 1) * Ps[i] - Rs[i] * TIC[0] -
                (x(x.size() - 1) * Ps[0] - Rs[0] * TIC[0]);
    int kv = -1;
    for (auto &frame : all_image_frame)
    {
        if (frame.second.is_key_frame)
        {
            ++kv;
            Vs[kv] = frame.second.R * x.segment<3>(kv * 3);
        }
    }
    for (auto &feature : f_manager.feature)
    {
        feature.used_num = feature.feature_per_frame.size();
        if (feature.used_num >= 2 && feature.start_frame < WINDOW_SIZE - 2)
            feature.estimated_depth *= x(x.size() - 1);
    }
    Matrix3d R0 = Utility::g2R(g);
    const double yaw = Utility::R2ypr(R0 * Rs[0]).x();
    R0 = Utility::ypr2R(Vector3d{-yaw, 0.0, 0.0}) * R0;
    g = R0 * g;
    for (int i = 0; i <= frame_count; ++i)
    {
        Ps[i] = R0 * Ps[i];
        Rs[i] = R0 * Rs[i];
        Vs[i] = R0 * Vs[i];
    }

    Vector2d vio_mean = Vector2d::Zero();
    Vector2d gnss_mean = Vector2d::Zero();
    for (const MatchedGnssPose &match : matched)
    {
        vio_mean += Ps[match.frame_index].head<2>();
        gnss_mean += match.enu.head<2>();
    }
    vio_mean /= static_cast<double>(matched.size());
    gnss_mean /= static_cast<double>(matched.size());
    Matrix2d covariance = Matrix2d::Zero();
    double source_variance = 0.0;
    for (const MatchedGnssPose &match : matched)
    {
        const Vector2d source = Ps[match.frame_index].head<2>() - vio_mean;
        const Vector2d target = match.enu.head<2>() - gnss_mean;
        covariance += target * source.transpose();
        source_variance += source.squaredNorm();
    }
    if (source_variance < 1e-8)
        return false;
    Eigen::JacobiSVD<Matrix2d> svd(
        covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Matrix2d rotation2 = svd.matrixU() * svd.matrixV().transpose();
    if (rotation2.determinant() < 0.0)
    {
        Matrix2d u = svd.matrixU();
        u.col(1) *= -1.0;
        rotation2 = u * svd.matrixV().transpose();
    }
    const double final_scale = svd.singularValues().sum() / source_variance;
    if (!std::isfinite(final_scale) || final_scale < 0.1 || final_scale > 10.0)
        return false;
    const Vector3d source_mean = [&]() {
        Vector3d result = Vector3d::Zero();
        for (const MatchedGnssPose &match : matched)
            result += Ps[match.frame_index];
        return result / static_cast<double>(matched.size());
    }();
    const double source_z_mean = source_mean.z();
    double gnss_z_mean = 0.0;
    for (const MatchedGnssPose &match : matched)
        gnss_z_mean += match.enu.z();
    gnss_z_mean /= static_cast<double>(matched.size());
    const Vector3d translation(
        gnss_mean.x() - final_scale * (rotation2 * vio_mean).x(),
        gnss_mean.y() - final_scale * (rotation2 * vio_mean).y(),
        gnss_z_mean - final_scale * source_z_mean);

    double residual_squared = 0.0;
    for (const MatchedGnssPose &match : matched)
    {
        const Vector3d prediction =
            Vector3d(final_scale * (rotation2 * Ps[match.frame_index].head<2>()).x() + translation.x(),
                     final_scale * (rotation2 * Ps[match.frame_index].head<2>()).y() + translation.y(),
                     final_scale * Ps[match.frame_index].z() + translation.z());
        residual_squared += (prediction - match.enu).squaredNorm();
    }
    const double rmse = std::sqrt(residual_squared / matched.size());
    if (!std::isfinite(rmse) || rmse > GNSS_INIT_MAX_RMSE_M)
    {
        ROS_WARN("GNSS initialization rejected Sim(2) RMSE %.3f m", rmse);
        return false;
    }

    Matrix3d world_rotation = Matrix3d::Identity();
    world_rotation.topLeftCorner<2, 2>() = rotation2;
    for (int i = 0; i <= frame_count; ++i)
    {
        Ps[i] = final_scale * world_rotation * Ps[i] + translation;
        Rs[i] = world_rotation * Rs[i];
        Vs[i] = final_scale * world_rotation * Vs[i];
    }
    g = world_rotation * g;
    for (auto &frame : all_image_frame)
    {
        frame.second.R = world_rotation * frame.second.R;
        frame.second.T = final_scale * world_rotation * frame.second.T + translation;
    }

    // The fixed-scale IMU alignment supplies a gravity-consistent velocity,
    // but in a weakly excited monocular window that velocity can still be
    // badly conditioned.  Seed the initial world-frame velocities from the
    // same GNSS positions that established the metric Sim(2).  This affects
    // only the one-time initialization state; subsequent velocity updates are
    // handled by the normal IMU/VIO optimizer.
    std::vector<Vector3d> matched_velocities(matched.size(), Vector3d::Zero());
    for (size_t i = 0; i < matched.size(); ++i)
    {
        size_t left = i;
        size_t right = i;
        while (left > 0 && matched[i].stamp - matched[left].stamp < 0.25)
            --left;
        while (right + 1 < matched.size() &&
               matched[right].stamp - matched[i].stamp < 0.25)
            ++right;
        if (left != i && right != i)
        {
            const double dt = matched[right].stamp - matched[left].stamp;
            if (dt > 1e-3)
                matched_velocities[i] =
                    (matched[right].enu - matched[left].enu) / dt;
        }
        else if (right != i)
        {
            const double dt = matched[right].stamp - matched[i].stamp;
            if (dt > 1e-3)
                matched_velocities[i] =
                    (matched[right].enu - matched[i].enu) / dt;
        }
        else if (left != i)
        {
            const double dt = matched[i].stamp - matched[left].stamp;
            if (dt > 1e-3)
                matched_velocities[i] =
                    (matched[i].enu - matched[left].enu) / dt;
        }
    }
    for (int frame_index = 0; frame_index <= frame_count; ++frame_index)
    {
        const double stamp = rclcpp::Time(Headers[frame_index].stamp).seconds();
        size_t nearest = 0;
        double nearest_dt = std::numeric_limits<double>::infinity();
        for (size_t i = 0; i < matched.size(); ++i)
        {
            const double dt = std::abs(matched[i].stamp - stamp);
            if (dt < nearest_dt)
            {
                nearest = i;
                nearest_dt = dt;
            }
        }
        Vs[frame_index] = matched_velocities[nearest];
    }
    ROS_INFO("GNSS velocity seed applied to %d initialization poses", frame_count + 1);

    dep = f_manager.getDepthVector();
    for (int i = 0; i < dep.size(); ++i)
        dep[i] = -1;
    f_manager.clearDepth(dep);
    f_manager.triangulate(Ps, &(tic_tmp[0]), &(RIC[0]));

    gnss_initialization_anchors.clear();
    for (const MatchedGnssPose &match : matched)
    {
        GnssInitializationAnchor anchor;
        anchor.stamp = match.stamp;
        anchor.position = match.enu;
        anchor.sigma_m = observations[match.observation_index].position_sigma_m;
        gnss_initialization_anchors.push_back(anchor);
    }
    gnss_initialization_anchor_active = !gnss_initialization_anchors.empty();
    gnss_initialization_anchor_optimizations_remaining =
        GNSS_INIT_ANCHOR_OPTIMIZATIONS;

    ROS_INFO("GNSS-assisted initialization accepted: samples=%zu baseline=%.2f m initial_scale=%.6f final_scale=%.6f yaw=%.3f deg translation=(%.2f, %.2f, %.2f) rmse=%.2f m",
             matched.size(), map_baseline, gnss_scale, final_scale,
             Utility::R2ypr(world_rotation).x(), translation.x(),
             translation.y(), translation.z(), rmse);
    return true;
}

bool Estimator::relativePose(Matrix3d &relative_R, Vector3d &relative_T, int &l)
{
    // find previous frame which contians enough correspondance and parallex with newest frame
    for (int i = 0; i < WINDOW_SIZE; i++)
    {
        vector<pair<Vector3d, Vector3d>> corres;
        corres = f_manager.getCorresponding(i, WINDOW_SIZE);
        if (corres.size() > 20)
        {
            double sum_parallax = 0;
            double average_parallax;
            for (int j = 0; j < int(corres.size()); j++)
            {
                Vector2d pts_0(corres[j].first(0), corres[j].first(1));
                Vector2d pts_1(corres[j].second(0), corres[j].second(1));
                double parallax = (pts_0 - pts_1).norm();
                sum_parallax = sum_parallax + parallax;

            }
            average_parallax = 1.0 * sum_parallax / int(corres.size());
            if(average_parallax * FOCAL_LENGTH >=
                   INITIAL_RELATIVE_PARALLAX_PX &&
               m_estimator.solveRelativeRT(corres, relative_R, relative_T))
            {
                l = i;
                ROS_DEBUG("average_parallax %f px (threshold %.2f) choose l %d and newest frame to triangulate the whole structure",
                          average_parallax * FOCAL_LENGTH,
                          INITIAL_RELATIVE_PARALLAX_PX, l);
                return true;
            }
        }
    }
    return false;
}

void Estimator::solveOdometry()
{
    if (frame_count < WINDOW_SIZE)
        return;
    if (solver_flag == NON_LINEAR)
    {
        TicToc t_tri;
        f_manager.triangulate(Ps, tic, ric);
        ROS_DEBUG("triangulation costs %f", t_tri.toc());
        optimization();
    }
}

void Estimator::vector2double()
{
    for (int i = 0; i <= WINDOW_SIZE; i++)
    {
        para_Pose[i][0] = Ps[i].x();
        para_Pose[i][1] = Ps[i].y();
        para_Pose[i][2] = Ps[i].z();
        Quaterniond q{Rs[i]};
        para_Pose[i][3] = q.x();
        para_Pose[i][4] = q.y();
        para_Pose[i][5] = q.z();
        para_Pose[i][6] = q.w();

        para_SpeedBias[i][0] = Vs[i].x();
        para_SpeedBias[i][1] = Vs[i].y();
        para_SpeedBias[i][2] = Vs[i].z();

        para_SpeedBias[i][3] = Bas[i].x();
        para_SpeedBias[i][4] = Bas[i].y();
        para_SpeedBias[i][5] = Bas[i].z();

        para_SpeedBias[i][6] = Bgs[i].x();
        para_SpeedBias[i][7] = Bgs[i].y();
        para_SpeedBias[i][8] = Bgs[i].z();
    }
    for (int i = 0; i < NUM_OF_CAM; i++)
    {
        para_Ex_Pose[i][0] = tic[i].x();
        para_Ex_Pose[i][1] = tic[i].y();
        para_Ex_Pose[i][2] = tic[i].z();
        Quaterniond q{ric[i]};
        para_Ex_Pose[i][3] = q.x();
        para_Ex_Pose[i][4] = q.y();
        para_Ex_Pose[i][5] = q.z();
        para_Ex_Pose[i][6] = q.w();
    }

    VectorXd dep = f_manager.getDepthVector();
    for (int i = 0; i < f_manager.getFeatureCount(); i++)
        para_Feature[i][0] = dep(i);
    if (ESTIMATE_TD)
        para_Td[0][0] = td;
}

void Estimator::double2vector()
{
    Vector3d origin_R0 = Utility::R2ypr(Rs[0]);
    Vector3d origin_P0 = Ps[0];

    if (failure_occur)
    {
        origin_R0 = Utility::R2ypr(last_R0);
        origin_P0 = last_P0;
        failure_occur = 0;
    }
    Vector3d origin_R00 = Utility::R2ypr(Quaterniond(para_Pose[0][6],
                                                      para_Pose[0][3],
                                                      para_Pose[0][4],
                                                      para_Pose[0][5]).toRotationMatrix());
    double y_diff = origin_R0.x() - origin_R00.x();
    //TODO
    Matrix3d rot_diff = Utility::ypr2R(Vector3d(y_diff, 0, 0));
    if (abs(abs(origin_R0.y()) - 90) < 1.0 || abs(abs(origin_R00.y()) - 90) < 1.0)
    {
        ROS_DEBUG("euler singular point!");
        rot_diff = Rs[0] * Quaterniond(para_Pose[0][6],
                                       para_Pose[0][3],
                                       para_Pose[0][4],
                                       para_Pose[0][5]).toRotationMatrix().transpose();
    }

    for (int i = 0; i <= WINDOW_SIZE; i++)
    {
        const Matrix3d optimized_R =
            Quaterniond(para_Pose[i][6], para_Pose[i][3],
                        para_Pose[i][4], para_Pose[i][5])
                .normalized()
                .toRotationMatrix();
        if (gnss_initialization_anchor_active)
        {
            // The one-shot GNSS factors already fix the global gauge. Do not
            // recenter or yaw-normalize their result in this first solve.
            Rs[i] = optimized_R;
            Ps[i] = Vector3d(para_Pose[i][0], para_Pose[i][1], para_Pose[i][2]);
            Vs[i] = Vector3d(para_SpeedBias[i][0],
                             para_SpeedBias[i][1],
                             para_SpeedBias[i][2]);
        }
        else
        {
            Rs[i] = rot_diff * optimized_R;
            Ps[i] = rot_diff * Vector3d(para_Pose[i][0] - para_Pose[0][0],
                                        para_Pose[i][1] - para_Pose[0][1],
                                        para_Pose[i][2] - para_Pose[0][2]) + origin_P0;
            Vs[i] = rot_diff * Vector3d(para_SpeedBias[i][0],
                                        para_SpeedBias[i][1],
                                        para_SpeedBias[i][2]);
        }

        Bas[i] = Vector3d(para_SpeedBias[i][3],
                          para_SpeedBias[i][4],
                          para_SpeedBias[i][5]);

        Bgs[i] = Vector3d(para_SpeedBias[i][6],
                          para_SpeedBias[i][7],
                          para_SpeedBias[i][8]);
    }

    for (int i = 0; i < NUM_OF_CAM; i++)
    {
        tic[i] = Vector3d(para_Ex_Pose[i][0],
                          para_Ex_Pose[i][1],
                          para_Ex_Pose[i][2]);
        ric[i] = Quaterniond(para_Ex_Pose[i][6],
                             para_Ex_Pose[i][3],
                             para_Ex_Pose[i][4],
                             para_Ex_Pose[i][5]).toRotationMatrix();
    }

    VectorXd dep = f_manager.getDepthVector();
    for (int i = 0; i < f_manager.getFeatureCount(); i++)
        dep(i) = para_Feature[i][0];
    f_manager.setDepth(dep);
    if (ESTIMATE_TD)
        td = para_Td[0][0];

}

bool Estimator::failureDetection()
{
    // Evaluate every check even when reset is disabled.  This preserves the
    // diagnostic messages for A/B experiments while making the reset policy
    // independently controllable by failure_detection_enabled.
    bool failure = false;
    if (f_manager.last_track_num < 2)
    {
        ROS_INFO(" little feature %d", f_manager.last_track_num);
        //return true;
    }
    if (Bas[WINDOW_SIZE].norm() > 2.5)
    {
        ROS_INFO(" big IMU acc bias estimation %f", Bas[WINDOW_SIZE].norm());
        failure = true;
    }
    if (Bgs[WINDOW_SIZE].norm() > 1.0)
    {
        ROS_INFO(" big IMU gyr bias estimation %f", Bgs[WINDOW_SIZE].norm());
        failure = true;
    }
    /*
    if (tic(0) > 1)
    {
        ROS_INFO(" big extri param estimation %d", tic(0) > 1);
        return true;
    }
    */
    Vector3d tmp_P = Ps[WINDOW_SIZE];
    if ((tmp_P - last_P).norm() > 5)
    {
        ROS_INFO(" big translation");
        failure = true;
    }
    if (abs(tmp_P.z() - last_P.z()) > 1)
    {
        ROS_INFO(" big z translation");
        failure = true;
    }
    Matrix3d tmp_R = Rs[WINDOW_SIZE];
    Matrix3d delta_R = tmp_R.transpose() * last_R;
    Quaterniond delta_Q(delta_R);
    double delta_angle;
    delta_angle = acos(delta_Q.w()) * 2.0 / 3.14 * 180.0;
    if (delta_angle > 50)
    {
        ROS_INFO(" big delta_angle ");
        //return true;
    }
    return FAILURE_DETECTION_ENABLED && failure;
}

void Estimator::optimization()
{
    auto diagnostics = OptimizationDiagnostics::create(*this);
    ceres::Problem problem;
    ceres::LossFunction *loss_function;
    //loss_function = new ceres::HuberLoss(1.0);
    loss_function = new ceres::CauchyLoss(1.0);
    for (int i = 0; i < WINDOW_SIZE + 1; i++)
    {
        ceres::LocalParameterization *local_parameterization = new PoseLocalParameterization();
        problem.AddParameterBlock(para_Pose[i], SIZE_POSE, local_parameterization);
        problem.AddParameterBlock(para_SpeedBias[i], SIZE_SPEEDBIAS);
    }
    for (int i = 0; i < NUM_OF_CAM; i++)
    {
        ceres::LocalParameterization *local_parameterization = new PoseLocalParameterization();
        problem.AddParameterBlock(para_Ex_Pose[i], SIZE_POSE, local_parameterization);
        if (!ESTIMATE_EXTRINSIC)
        {
            ROS_DEBUG("fix extinsic param");
            problem.SetParameterBlockConstant(para_Ex_Pose[i]);
        }
        else
            ROS_DEBUG("estimate extinsic param");
    }
    if (ESTIMATE_TD)
    {
        problem.AddParameterBlock(para_Td[0], 1);
        //problem.SetParameterBlockConstant(para_Td[0]);
    }

    TicToc t_whole, t_prepare;
    vector2double();

    if (gnss_initialization_anchor_active)
    {
        int factor_count = 0;
        for (int frame_index = 0; frame_index <= WINDOW_SIZE; ++frame_index)
        {
            const GnssInitializationAnchor *best_anchor = nullptr;
            double best_dt = GNSS_INIT_ASSOCIATION_TOLERANCE_SEC;
            const double stamp = rclcpp::Time(Headers[frame_index].stamp).seconds();
            for (const GnssInitializationAnchor &anchor :
                 gnss_initialization_anchors)
            {
                const double dt = std::abs(anchor.stamp - stamp);
                if (dt <= best_dt)
                {
                    best_dt = dt;
                    best_anchor = &anchor;
                }
            }
            if (!best_anchor)
                continue;
            const Eigen::Vector2d target = best_anchor->position.head<2>();
            const auto id = problem.AddResidualBlock(
                new GnssInitializationPositionFactor(target, best_anchor->sigma_m),
                new ceres::HuberLoss(1.0), para_Pose[frame_index]);
            if (diagnostics) diagnostics->residual(OptimizationDiagnostics::GNSS, id);
            ++factor_count;
        }
        ROS_INFO("GNSS initialization anchors active: %d pose factors, %d optimizations remaining",
                 factor_count, gnss_initialization_anchor_optimizations_remaining);
    }

    if (last_marginalization_info)
    {
        // construct new marginlization_factor
        MarginalizationFactor *marginalization_factor = new MarginalizationFactor(last_marginalization_info);
        const auto id = problem.AddResidualBlock(marginalization_factor, NULL,
                                                 last_marginalization_parameter_blocks);
        if (diagnostics) diagnostics->residual(OptimizationDiagnostics::MARGINALIZATION, id);
    }

    // Keep the initial bias prior independent from the IMU noise model.  It
    // is deliberately optional because a zero-mean prior is not universally
    // valid for a moving platform with an unknown startup bias.
    if (USE_INITIAL_BIAS_PRIOR && first_opt)
    {
        BiasFactor *bias_factor = new BiasFactor();
        const auto id = problem.AddResidualBlock(bias_factor, NULL, para_SpeedBias[0]);
        if (diagnostics) diagnostics->residual(OptimizationDiagnostics::BIAS, id);
    }

    for (int i = 0; i < WINDOW_SIZE; i++)
    {
        int j = i + 1;
        if (pre_integrations[j]->sum_dt > 10.0)
            continue;
        IMUFactor* imu_factor = new IMUFactor(pre_integrations[j]);
        const auto id = problem.AddResidualBlock(imu_factor, NULL, para_Pose[i], para_SpeedBias[i], para_Pose[j], para_SpeedBias[j]);
        if (diagnostics) diagnostics->residual(OptimizationDiagnostics::IMU, id);
    }
    int f_m_cnt = 0;
    int feature_index = -1;
    for (auto &it_per_id : f_manager.feature)
    {
        it_per_id.used_num = it_per_id.feature_per_frame.size();
        if (!(it_per_id.used_num >= 2 && it_per_id.start_frame < WINDOW_SIZE - 2))
            continue;
 
        ++feature_index;

        int imu_i = it_per_id.start_frame, imu_j = imu_i - 1;
        
        Vector3d pts_i = it_per_id.feature_per_frame[0].point;
        const double feature_distance_weight =
            featureDistanceWeight(it_per_id.estimated_depth);
        if (diagnostics) diagnostics->feature(it_per_id.estimated_depth, feature_distance_weight);

        for (auto &it_per_frame : it_per_id.feature_per_frame)
        {
            imu_j++;
            if (imu_i == imu_j)
            {
                continue;
            }
            Vector3d pts_j = it_per_frame.point;
            if (ESTIMATE_TD)
            {
                    ProjectionTdFactor *f_td = new ProjectionTdFactor(pts_i, pts_j, it_per_id.feature_per_frame[0].velocity, it_per_frame.velocity,
                                                                     it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td,
                                                                     it_per_id.feature_per_frame[0].uv.y(), it_per_frame.uv.y(),
                                                                     feature_distance_weight);
                    const auto id = problem.AddResidualBlock(f_td, loss_function, para_Pose[imu_i], para_Pose[imu_j], para_Ex_Pose[0], para_Feature[feature_index], para_Td[0]);
                    if (diagnostics) diagnostics->residual(OptimizationDiagnostics::VISUAL, id);
                    /*
                    double **para = new double *[5];
                    para[0] = para_Pose[imu_i];
                    para[1] = para_Pose[imu_j];
                    para[2] = para_Ex_Pose[0];
                    para[3] = para_Feature[feature_index];
                    para[4] = para_Td[0];
                    f_td->check(para);
                    */
            }
            else
            {
                ProjectionFactor *f = new ProjectionFactor(
                    pts_i, pts_j, feature_distance_weight);
                const auto id = problem.AddResidualBlock(f, loss_function, para_Pose[imu_i], para_Pose[imu_j], para_Ex_Pose[0], para_Feature[feature_index]);
                if (diagnostics) diagnostics->residual(OptimizationDiagnostics::VISUAL, id);
            }
            f_m_cnt++;
        }
    }

    ROS_DEBUG("visual measurement count: %d", f_m_cnt);
    ROS_DEBUG("prepare for ceres: %f", t_prepare.toc());

    ceres::Solver::Options options;

    options.linear_solver_type = ceres::DENSE_SCHUR;
    //options.num_threads = 2;
    options.trust_region_strategy_type = ceres::DOGLEG;
    options.max_num_iterations = NUM_ITERATIONS;
    //options.use_explicit_schur_complement = true;
    //options.minimizer_progress_to_stdout = true;
    //options.use_nonmonotonic_steps = true;
    if (marginalization_flag == MARGIN_OLD)
        options.max_solver_time_in_seconds = SOLVER_TIME * 4.0 / 5.0;
    else
        options.max_solver_time_in_seconds = SOLVER_TIME;
    if (diagnostics) diagnostics->beforeSolve(problem);
    TicToc t_solver;
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);
    //cout << summary.BriefReport() << endl;
    ROS_DEBUG("Iterations : %d", static_cast<int>(summary.iterations.size()));
    ROS_DEBUG("solver costs: %f", t_solver.toc());

    recordRelativeCovariance(problem, *this, summary);
    double2vector();
    if (diagnostics) diagnostics->afterSolve(problem, *this, summary);
    if (gnss_initialization_anchor_active)
    {
        --gnss_initialization_anchor_optimizations_remaining;
        if (gnss_initialization_anchor_optimizations_remaining <= 0)
        {
            gnss_initialization_anchor_active = false;
            ROS_INFO("GNSS initialization anchors consumed after settling window");
        }
    }

    TicToc t_whole_marginalization;
    if (marginalization_flag == MARGIN_OLD)
    {
        MarginalizationInfo *marginalization_info = new MarginalizationInfo();
        vector2double();

        if (last_marginalization_info)
        {
            vector<int> drop_set;
            for (int i = 0; i < static_cast<int>(last_marginalization_parameter_blocks.size()); i++)
            {
                if (last_marginalization_parameter_blocks[i] == para_Pose[0] ||
                    last_marginalization_parameter_blocks[i] == para_SpeedBias[0])
                    drop_set.push_back(i);
            }
            // construct new marginlization_factor
            MarginalizationFactor *marginalization_factor = new MarginalizationFactor(last_marginalization_info);
            ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(marginalization_factor, NULL,
                                                                           last_marginalization_parameter_blocks,
                                                                           drop_set);

            marginalization_info->addResidualBlockInfo(residual_block_info);
        }

        {
            if (USE_INITIAL_BIAS_PRIOR && first_opt)
            {
                BiasFactor *bias_factor = new BiasFactor();
                ResidualBlockInfo *bias_info = new ResidualBlockInfo(
                    bias_factor, NULL, vector<double *>{para_SpeedBias[0]},
                    vector<int>{0});
                marginalization_info->addResidualBlockInfo(bias_info);
                first_opt = false;
            }

            if (pre_integrations[1]->sum_dt < 10.0)
            {
                IMUFactor* imu_factor = new IMUFactor(pre_integrations[1]);
                ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(imu_factor, NULL,
                                                                           vector<double *>{para_Pose[0], para_SpeedBias[0], para_Pose[1], para_SpeedBias[1]},
                                                                           vector<int>{0, 1});
                marginalization_info->addResidualBlockInfo(residual_block_info);
            }
        }

        {
            int feature_index = -1;
            for (auto &it_per_id : f_manager.feature)
            {
                it_per_id.used_num = it_per_id.feature_per_frame.size();
                if (!(it_per_id.used_num >= 2 && it_per_id.start_frame < WINDOW_SIZE - 2))
                    continue;

                ++feature_index;

                int imu_i = it_per_id.start_frame, imu_j = imu_i - 1;
                if (imu_i != 0)
                    continue;

                Vector3d pts_i = it_per_id.feature_per_frame[0].point;
                const double feature_distance_weight =
                    featureDistanceWeight(it_per_id.estimated_depth);

                for (auto &it_per_frame : it_per_id.feature_per_frame)
                {
                    imu_j++;
                    if (imu_i == imu_j)
                        continue;

                    Vector3d pts_j = it_per_frame.point;
                    if (ESTIMATE_TD)
                    {
                        ProjectionTdFactor *f_td = new ProjectionTdFactor(pts_i, pts_j, it_per_id.feature_per_frame[0].velocity, it_per_frame.velocity,
                                                                          it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td,
                                                                          it_per_id.feature_per_frame[0].uv.y(), it_per_frame.uv.y(),
                                                                          feature_distance_weight);
                        ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(f_td, loss_function,
                                                                                        vector<double *>{para_Pose[imu_i], para_Pose[imu_j], para_Ex_Pose[0], para_Feature[feature_index], para_Td[0]},
                                                                                        vector<int>{0, 3});
                        marginalization_info->addResidualBlockInfo(residual_block_info);
                    }
                    else
                    {
                        ProjectionFactor *f = new ProjectionFactor(
                            pts_i, pts_j, feature_distance_weight);
                        ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(f, loss_function,
                                                                                       vector<double *>{para_Pose[imu_i], para_Pose[imu_j], para_Ex_Pose[0], para_Feature[feature_index]},
                                                                                       vector<int>{0, 3});
                        marginalization_info->addResidualBlockInfo(residual_block_info);
                    }
                }
            }
        }

        TicToc t_pre_margin;
        marginalization_info->preMarginalize();
        ROS_DEBUG("pre marginalization %f ms", t_pre_margin.toc());
        
        TicToc t_margin;
        marginalization_info->marginalize();
        ROS_DEBUG("marginalization %f ms", t_margin.toc());

        std::unordered_map<long, double *> addr_shift;
        for (int i = 1; i <= WINDOW_SIZE; i++)
        {
            addr_shift[reinterpret_cast<long>(para_Pose[i])] = para_Pose[i - 1];
            addr_shift[reinterpret_cast<long>(para_SpeedBias[i])] = para_SpeedBias[i - 1];
        }
        for (int i = 0; i < NUM_OF_CAM; i++)
            addr_shift[reinterpret_cast<long>(para_Ex_Pose[i])] = para_Ex_Pose[i];
        if (ESTIMATE_TD)
        {
            addr_shift[reinterpret_cast<long>(para_Td[0])] = para_Td[0];
        }
        vector<double *> parameter_blocks = marginalization_info->getParameterBlocks(addr_shift);

        if (last_marginalization_info)
            delete last_marginalization_info;
        last_marginalization_info = marginalization_info;
        last_marginalization_parameter_blocks = parameter_blocks;
        
    }
    else
    {
        if (last_marginalization_info &&
            std::count(std::begin(last_marginalization_parameter_blocks), std::end(last_marginalization_parameter_blocks), para_Pose[WINDOW_SIZE - 1]))
        {

            MarginalizationInfo *marginalization_info = new MarginalizationInfo();
            vector2double();
            if (last_marginalization_info)
            {
                vector<int> drop_set;
                for (int i = 0; i < static_cast<int>(last_marginalization_parameter_blocks.size()); i++)
                {
                    ROS_ASSERT(last_marginalization_parameter_blocks[i] != para_SpeedBias[WINDOW_SIZE - 1]);
                    if (last_marginalization_parameter_blocks[i] == para_Pose[WINDOW_SIZE - 1])
                        drop_set.push_back(i);
                }
                // construct new marginlization_factor
                MarginalizationFactor *marginalization_factor = new MarginalizationFactor(last_marginalization_info);
                ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(marginalization_factor, NULL,
                                                                               last_marginalization_parameter_blocks,
                                                                               drop_set);

                marginalization_info->addResidualBlockInfo(residual_block_info);
            }

            TicToc t_pre_margin;
            ROS_DEBUG("begin marginalization");
            marginalization_info->preMarginalize();
            ROS_DEBUG("end pre marginalization, %f ms", t_pre_margin.toc());

            TicToc t_margin;
            ROS_DEBUG("begin marginalization");
            marginalization_info->marginalize();
            ROS_DEBUG("end marginalization, %f ms", t_margin.toc());
            
            std::unordered_map<long, double *> addr_shift;
            for (int i = 0; i <= WINDOW_SIZE; i++)
            {
                if (i == WINDOW_SIZE - 1)
                    continue;
                else if (i == WINDOW_SIZE)
                {
                    addr_shift[reinterpret_cast<long>(para_Pose[i])] = para_Pose[i - 1];
                    addr_shift[reinterpret_cast<long>(para_SpeedBias[i])] = para_SpeedBias[i - 1];
                }
                else
                {
                    addr_shift[reinterpret_cast<long>(para_Pose[i])] = para_Pose[i];
                    addr_shift[reinterpret_cast<long>(para_SpeedBias[i])] = para_SpeedBias[i];
                }
            }
            for (int i = 0; i < NUM_OF_CAM; i++)
                addr_shift[reinterpret_cast<long>(para_Ex_Pose[i])] = para_Ex_Pose[i];
            if (ESTIMATE_TD)
            {
                addr_shift[reinterpret_cast<long>(para_Td[0])] = para_Td[0];
            }
            
            vector<double *> parameter_blocks = marginalization_info->getParameterBlocks(addr_shift);
            if (last_marginalization_info)
                delete last_marginalization_info;
            last_marginalization_info = marginalization_info;
            last_marginalization_parameter_blocks = parameter_blocks;
            
        }
    }
    ROS_DEBUG("whole marginalization costs: %f", t_whole_marginalization.toc());
    
    ROS_DEBUG("whole time for ceres: %f", t_whole.toc());
}

void Estimator::slideWindow()
{
    TicToc t_margin;
    if (marginalization_flag == MARGIN_OLD)
    {
        double t_0 = rclcpp::Time(Headers[0].stamp).seconds();
        back_R0 = Rs[0];
        back_P0 = Ps[0];
        if (frame_count == WINDOW_SIZE)
        {
            for (int i = 0; i < WINDOW_SIZE; i++)
            {
                Rs[i].swap(Rs[i + 1]);

                std::swap(pre_integrations[i], pre_integrations[i + 1]);

                dt_buf[i].swap(dt_buf[i + 1]);
                linear_acceleration_buf[i].swap(linear_acceleration_buf[i + 1]);
                angular_velocity_buf[i].swap(angular_velocity_buf[i + 1]);

                Headers[i] = Headers[i + 1];
                Ps[i].swap(Ps[i + 1]);
                Vs[i].swap(Vs[i + 1]);
                Bas[i].swap(Bas[i + 1]);
                Bgs[i].swap(Bgs[i + 1]);
            }
            Headers[WINDOW_SIZE] = Headers[WINDOW_SIZE - 1];
            Ps[WINDOW_SIZE] = Ps[WINDOW_SIZE - 1];
            Vs[WINDOW_SIZE] = Vs[WINDOW_SIZE - 1];
            Rs[WINDOW_SIZE] = Rs[WINDOW_SIZE - 1];
            Bas[WINDOW_SIZE] = Bas[WINDOW_SIZE - 1];
            Bgs[WINDOW_SIZE] = Bgs[WINDOW_SIZE - 1];

            delete pre_integrations[WINDOW_SIZE];
            pre_integrations[WINDOW_SIZE] = new IntegrationBase{acc_0, gyr_0, Bas[WINDOW_SIZE], Bgs[WINDOW_SIZE]};

            dt_buf[WINDOW_SIZE].clear();
            linear_acceleration_buf[WINDOW_SIZE].clear();
            angular_velocity_buf[WINDOW_SIZE].clear();

            if (true || solver_flag == INITIAL)
            {
                map<double, ImageFrame>::iterator it_0;
                it_0 = all_image_frame.find(t_0);
                delete it_0->second.pre_integration;
                it_0->second.pre_integration = nullptr;
 
                for (map<double, ImageFrame>::iterator it = all_image_frame.begin(); it != it_0; ++it)
                {
                    if (it->second.pre_integration)
                        delete it->second.pre_integration;
                    it->second.pre_integration = NULL;
                }

                all_image_frame.erase(all_image_frame.begin(), it_0);
                all_image_frame.erase(t_0);

            }
            slideWindowOld();
        }
    }
    else
    {
        if (frame_count == WINDOW_SIZE)
        {
            for (unsigned int i = 0; i < dt_buf[frame_count].size(); i++)
            {
                double tmp_dt = dt_buf[frame_count][i];
                Vector3d tmp_linear_acceleration = linear_acceleration_buf[frame_count][i];
                Vector3d tmp_angular_velocity = angular_velocity_buf[frame_count][i];

                pre_integrations[frame_count - 1]->push_back(tmp_dt, tmp_linear_acceleration, tmp_angular_velocity);

                dt_buf[frame_count - 1].push_back(tmp_dt);
                linear_acceleration_buf[frame_count - 1].push_back(tmp_linear_acceleration);
                angular_velocity_buf[frame_count - 1].push_back(tmp_angular_velocity);
            }

            Headers[frame_count - 1] = Headers[frame_count];
            Ps[frame_count - 1] = Ps[frame_count];
            Vs[frame_count - 1] = Vs[frame_count];
            Rs[frame_count - 1] = Rs[frame_count];
            Bas[frame_count - 1] = Bas[frame_count];
            Bgs[frame_count - 1] = Bgs[frame_count];

            delete pre_integrations[WINDOW_SIZE];
            pre_integrations[WINDOW_SIZE] = new IntegrationBase{acc_0, gyr_0, Bas[WINDOW_SIZE], Bgs[WINDOW_SIZE]};

            dt_buf[WINDOW_SIZE].clear();
            linear_acceleration_buf[WINDOW_SIZE].clear();
            angular_velocity_buf[WINDOW_SIZE].clear();

            slideWindowNew();
        }
    }
}

// real marginalization is removed in solve_ceres()
void Estimator::slideWindowNew()
{
    sum_of_front++;
    f_manager.removeFront(frame_count);
}
// real marginalization is removed in solve_ceres()
void Estimator::slideWindowOld()
{
    sum_of_back++;

    bool shift_depth = solver_flag == NON_LINEAR ? true : false;
    if (shift_depth)
    {
        Matrix3d R0, R1;
        Vector3d P0, P1;
        R0 = back_R0 * ric[0];
        R1 = Rs[0] * ric[0];
        P0 = back_P0 + back_R0 * tic[0];
        P1 = Ps[0] + Rs[0] * tic[0];
        f_manager.removeBackShiftDepth(R0, P0, R1, P1);
    }
    else
        f_manager.removeBack();
}
// End of estimator implementation.
