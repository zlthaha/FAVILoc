#pragma once

// Optional, read-only estimator tracing. Enable with VINS_DIAGNOSTICS_PATH.
// No residual, parameter, solver option or state is changed by this recorder.
#include "../estimator.h"
#include <array>
#include <cstdlib>
#include <iomanip>
#include <limits>
#include <memory>

class OptimizationDiagnostics
{
public:
    enum Group { IMU, VISUAL, MARGINALIZATION, BIAS, GNSS, GROUP_COUNT };

    static std::unique_ptr<OptimizationDiagnostics> create(const Estimator &estimator)
    {
        const char *path = std::getenv("VINS_DIAGNOSTICS_PATH");
        if (!path || !*path)
            return nullptr;
        return std::unique_ptr<OptimizationDiagnostics>(
            new OptimizationDiagnostics(estimator, path));
    }

    void residual(Group group, ceres::ResidualBlockId id)
    {
        blocks_[group].push_back(id);
    }

    void feature(double depth, double weight)
    {
        if (std::isfinite(depth) && depth > 0.0)
            depths_.push_back(depth);
        weights_.push_back(weight);
    }

    void beforeSolve(ceres::Problem &problem)
    {
        costs(problem, "before");
        add("feature_count", weights_.size());
        add("depth_p50_m", percentile(depths_, .5));
        add("depth_p95_m", percentile(depths_, .95));
        add("depth_max_m", percentile(depths_, 1.0));
        add("weight_p50", percentile(weights_, .5));
        add("weight_p95", percentile(weights_, .95));
        add("weight_max", percentile(weights_, 1.0));
    }

    void afterSolve(ceres::Problem &problem, const Estimator &estimator,
                    const ceres::Solver::Summary &summary)
    {
        costs(problem, "after");
        state(estimator, "after");
        add("solver_initial_cost", summary.initial_cost);
        add("solver_final_cost", summary.final_cost);
        add("solver_iterations", summary.iterations.size());
        add("solver_successful_steps", summary.num_successful_steps);
        add("solver_unsuccessful_steps", summary.num_unsuccessful_steps);
        add("solver_total_time_sec", summary.total_time_in_seconds);
        add("solver_termination_type", summary.termination_type);
        add("solver_solution_usable", summary.IsSolutionUsable());
        add("ba_change_m_s2", (estimator.Bas[WINDOW_SIZE] - before_ba_).norm());
        add("bg_change_rad_s", (estimator.Bgs[WINDOW_SIZE] - before_bg_).norm());
        const Eigen::Vector3d before_gravity = before_R_.row(2).transpose();
        const Eigen::Vector3d after_gravity = estimator.Rs[WINDOW_SIZE].row(2).transpose();
        add("optimization_tilt_change_deg", 180.0 / M_PI * std::acos(
            std::max(-1.0, std::min(1.0, before_gravity.dot(after_gravity)))));
        Writer &writer = output(path_);
        if (!writer.main.is_open())
            return;
        if (!writer.header)
        {
            for (size_t i = 0; i < values_.size(); ++i)
                writer.main << (i ? "\t" : "") << values_[i].first;
            writer.main << "\n";
            writer.nodes << "timestamp\tnode\tnode_timestamp\tstage\tqx\tqy\tqz\tqw"
                         << "\tpx\tpy\tpz\tvx\tvy\tvz\tbax\tbay\tbaz\tbgx\tbgy\tbgz\n";
            writer.header = true;
        }
        for (size_t i = 0; i < values_.size(); ++i)
            writer.main << (i ? "\t" : "") << values_[i].second;
        writer.main << "\n";
        nodeStates(writer.nodes, before_nodes_, "before", estimator);
        std::array<NodeState, WINDOW_SIZE + 1> after_nodes;
        snapshot(estimator, after_nodes);
        nodeStates(writer.nodes, after_nodes, "after", estimator);
        writer.main.flush();
        writer.nodes.flush();
    }

private:
    struct NodeState
    {
        Eigen::Quaterniond q;
        Eigen::Vector3d p, v, ba, bg;
    };
    struct Writer
    {
        explicit Writer(const std::string &path)
            : main(path), nodes(path + ".nodes.tsv")
        {
            main << std::setprecision(17);
            nodes << std::setprecision(17);
            if (!main.is_open() || !nodes.is_open())
                ROS_ERROR("Cannot open VINS diagnostic output: %s", path.c_str());
        }
        std::ofstream main, nodes;
        bool header = false;
    };
    static Writer &output(const std::string &path)
    {
        static Writer writer(path);
        return writer;
    }
    explicit OptimizationDiagnostics(const Estimator &estimator, const std::string &path)
        : path_(path), before_R_(estimator.Rs[WINDOW_SIZE]),
          before_ba_(estimator.Bas[WINDOW_SIZE]), before_bg_(estimator.Bgs[WINDOW_SIZE])
    {
        add("timestamp", rclcpp::Time(estimator.Headers[WINDOW_SIZE].stamp).seconds());
        add("imu_timestamp", rclcpp::Time(estimator.Headers[WINDOW_SIZE].stamp).seconds() + estimator.td);
        add("window_start_timestamp", rclcpp::Time(estimator.Headers[0].stamp).seconds());
        add("marginalization_flag", estimator.marginalization_flag);
        add("first_opt", estimator.first_opt);
        add("gnss_anchors_active", estimator.gnss_initialization_anchor_active);
        add("max_solver_time_sec", SOLVER_TIME *
            (estimator.marginalization_flag == Estimator::MARGIN_OLD ? .8 : 1.0));
        vector("gravity_state", estimator.g);
        vector("gravity_factor", G);
        state(estimator, "before");
        snapshot(estimator, before_nodes_);
        if (estimator.pre_integrations[WINDOW_SIZE])
        {
            const IntegrationBase &pre = *estimator.pre_integrations[WINDOW_SIZE];
            add("latest_preintegration_dt_sec", pre.sum_dt);
            vector("latest_linearized_ba", pre.linearized_ba);
            vector("latest_linearized_bg", pre.linearized_bg);
            add("latest_rotation_covariance_trace", pre.covariance.block<3, 3>(O_R, O_R).trace());
        }
    }
    void add(const std::string &name, double value) { values_.emplace_back(name, value); }
    void vector(const std::string &prefix, const Eigen::Vector3d &v)
    {
        add(prefix + "_x", v.x()); add(prefix + "_y", v.y()); add(prefix + "_z", v.z());
    }
    void state(const Estimator &estimator, const std::string &prefix)
    {
        const Eigen::Quaterniond q(estimator.Rs[WINDOW_SIZE]);
        add(prefix + "_qx", q.x()); add(prefix + "_qy", q.y());
        add(prefix + "_qz", q.z()); add(prefix + "_qw", q.w());
        vector(prefix + "_position", estimator.Ps[WINDOW_SIZE]);
        vector(prefix + "_velocity", estimator.Vs[WINDOW_SIZE]);
        vector(prefix + "_ba", estimator.Bas[WINDOW_SIZE]);
        vector(prefix + "_bg", estimator.Bgs[WINDOW_SIZE]);
    }
    void costs(ceres::Problem &problem, const std::string &prefix)
    {
        const char *names[] = {"imu", "visual", "marginalization", "bias", "gnss"};
        for (int i = 0; i < GROUP_COUNT; ++i)
        {
            if (prefix == "before")
                add(std::string(names[i]) + "_factor_count", blocks_[i].size());
            double cost = 0.0;
            if (!blocks_[i].empty())
            {
                ceres::Problem::EvaluateOptions options;
                options.residual_blocks = blocks_[i];
                if (!problem.Evaluate(options, &cost, nullptr, nullptr, nullptr))
                    cost = std::numeric_limits<double>::quiet_NaN();
            }
            add(prefix + "_" + names[i] + "_cost", cost);
        }
    }
    static double percentile(std::vector<double> values, double fraction)
    {
        if (values.empty()) return std::numeric_limits<double>::quiet_NaN();
        std::sort(values.begin(), values.end());
        return values[static_cast<size_t>(fraction * (values.size() - 1))];
    }
    static void snapshot(const Estimator &estimator,
                         std::array<NodeState, WINDOW_SIZE + 1> &states)
    {
        for (int i = 0; i <= WINDOW_SIZE; ++i)
            states[i] = {Eigen::Quaterniond(estimator.Rs[i]), estimator.Ps[i],
                         estimator.Vs[i], estimator.Bas[i], estimator.Bgs[i]};
    }
    static void nodeStates(std::ofstream &stream,
                           const std::array<NodeState, WINDOW_SIZE + 1> &states,
                           const char *stage, const Estimator &estimator)
    {
        for (int i = 0; i <= WINDOW_SIZE; ++i)
        {
            const NodeState &s = states[i];
            stream << rclcpp::Time(estimator.Headers[WINDOW_SIZE].stamp).seconds() << "\t" << i
                   << "\t" << rclcpp::Time(estimator.Headers[i].stamp).seconds() << "\t" << stage
                   << "\t" << s.q.x() << "\t" << s.q.y() << "\t" << s.q.z() << "\t" << s.q.w();
            for (const Eigen::Vector3d &v : {s.p, s.v, s.ba, s.bg})
                stream << "\t" << v.x() << "\t" << v.y() << "\t" << v.z();
            stream << "\n";
        }
    }
    std::string path_;
    Eigen::Matrix3d before_R_;
    Eigen::Vector3d before_ba_, before_bg_;
    std::array<NodeState, WINDOW_SIZE + 1> before_nodes_;
    std::array<std::vector<ceres::ResidualBlockId>, GROUP_COUNT> blocks_;
    std::vector<std::pair<std::string, double>> values_;
    std::vector<double> depths_, weights_;
};
