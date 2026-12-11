// Offline batch entry to the production QueryImagePreprocessor. No GT used.
#include "loose_vpr_query/query_image_preprocessor.h"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/core.hpp>
#include <iostream>
#include <vector>

int main(int argc, char** argv)
{
    if (argc != 4)
    {
        std::cerr << "usage: preprocess_query_images INPUT.json OUTPUT_DIR DIVISOR\n";
        return 2;
    }
    try
    {
        cv::setNumThreads(2);
        cv::FileStorage input(argv[1], cv::FileStorage::READ);
        if (!input.isOpened()) throw std::runtime_error("cannot open input manifest");
        loose_vpr_query::QueryImagePreprocessorConfig config;
        config.input_size = cv::Size((int)input["input_width"], (int)input["input_height"]);
        std::vector<double> k, d;
        input["K"] >> k; input["D"] >> d;
        if (k.size() != 9) throw std::runtime_error("K must contain nine elements");
        config.camera_matrix = cv::Mat(k).reshape(1,3).clone();
        config.distortion = cv::Mat(d).clone();
        config.distortion_model = "plumb_bob";
        config.gsd_downsample_factor = std::stoi(argv[3]);
        loose_vpr_query::QueryImagePreprocessor preprocessor(config);
        const std::string directory(argv[2]);
        cv::FileStorage metadata(directory+"/geometry.json", cv::FileStorage::WRITE | cv::FileStorage::FORMAT_JSON);
        metadata << "queries" << "[";
        for (const auto& entry : input["queries"])
        {
            const int qid = (int)entry["query_id"];
            std::vector<double> q;
            entry["rectification_camera_xyzw"] >> q;
            if (q.size()!=4) throw std::runtime_error("quaternion must have four components");
            Eigen::Quaterniond orientation(q[3],q[0],q[1],q[2]);
            // Prefer full-precision saved ROS metadata over rounded TSV
            // quaternions when the original run used VIO inclination.
            if (!entry["body_xyzw"].empty())
            {
                std::vector<double> body, bc;
                entry["body_xyzw"] >> body; entry["body_camera_xyzw"] >> bc;
                if (body.size()!=4 || bc.size()!=4) throw std::runtime_error("invalid saved extrinsic");
                orientation = (Eigen::Quaterniond(body[3],body[0],body[1],body[2]) *
                               Eigen::Quaterniond(bc[3],bc[0],bc[1],bc[2])).normalized();
            }
            const cv::Mat raw = cv::imread((std::string)entry["raw_image"], cv::IMREAD_COLOR);
            loose_vpr_query::ProcessedQueryImage output;
            std::string error;
            if (!preprocessor.process(raw, orientation,
                                      (int)entry["north_rotation_valid"] != 0,
                                      (double)entry["north_rotation_deg"], &output, &error))
                throw std::runtime_error(std::to_string(qid)+": "+error);
            const std::string prefix = directory+"/"+std::to_string(qid);
            if (!cv::imwrite(prefix+".png", output.image) ||
                !cv::imwrite(prefix+"_mask.png", output.valid_mask))
                throw std::runtime_error("cannot write preprocessed images");
            std::vector<double> kout(output.camera_matrix.ptr<double>(), output.camera_matrix.ptr<double>()+9);
            metadata << "{" << "query_id" << qid << "image" << prefix+".png"
                     << "mask" << prefix+"_mask.png" << "K" << kout
                     << "width" << output.image.cols << "height" << output.image.rows
                     << "valid_mask_ratio" << output.valid_mask_ratio
                     << "input_resize_ms" << output.input_resize_ms
                     << "composite_map_ms" << output.composite_map_ms
                     << "composite_remap_ms" << output.composite_remap_ms << "}";
        }
        metadata << "]";
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << '\n'; return 1;
    }
    return 0;
}
