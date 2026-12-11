//
// Created by haoyuefan on 2021/9/22.
//

#include "light_glue.h"
#include "logger.h"

#include <cfloat>
#include <fstream>
#include <opencv2/opencv.hpp>
#include <unordered_map>
#include <utility>

using namespace tensorrt_log;
using namespace tensorrt_buffer;

SuperPointLightGlue::SuperPointLightGlue(const PointMatcherConfig &lightglue_config) : lightglue_config_(lightglue_config), engine_(nullptr) {
  setReportableSeverity(Logger::Severity::kERROR);
}

bool SuperPointLightGlue::build() {
  if (lightglue_config_.input_tensor_names.size() != 4 || lightglue_config_.output_tensor_names.size() != 1) {
    gLogError << "LightGlue expects four input tensor names and one output tensor name" << std::endl;
    return false;
  }
  if (deserialize_engine()) {
    return true;
  }

  auto builder = TensorRTUniquePtr<nvinfer1::IBuilder>(nvinfer1::createInferBuilder(gLogger.getTRTLogger()));
  if (!builder) {
    return false;
  }

  const auto explicit_batch = 1U << static_cast<uint32_t>(nvinfer1::NetworkDefinitionCreationFlag::kEXPLICIT_BATCH);
  auto network = TensorRTUniquePtr<nvinfer1::INetworkDefinition>(builder->createNetworkV2(explicit_batch));
  if (!network) {
    return false;
  }

  auto config = TensorRTUniquePtr<nvinfer1::IBuilderConfig>(builder->createBuilderConfig());
  if (!config) {
    return false;
  }

  auto parser = TensorRTUniquePtr<nvonnxparser::IParser>(nvonnxparser::createParser(*network, gLogger.getTRTLogger()));
  if (!parser) {
    return false;
  }

  auto profile = builder->createOptimizationProfile();
  if (!profile) {
    return false;
  }
  const auto setPointProfile = [&](const std::string& name, int feature_width) {
    return profile->setDimensions(name.c_str(), nvinfer1::OptProfileSelector::kMIN,
                                  nvinfer1::Dims3(1, 1, feature_width)) &&
           profile->setDimensions(name.c_str(), nvinfer1::OptProfileSelector::kOPT,
                                  nvinfer1::Dims3(1, 512, feature_width)) &&
           profile->setDimensions(name.c_str(), nvinfer1::OptProfileSelector::kMAX,
                                  nvinfer1::Dims3(1, 1024, feature_width));
  };
  if (!setPointProfile(lightglue_config_.input_tensor_names[0], 2) ||
      !setPointProfile(lightglue_config_.input_tensor_names[1], 2) ||
      !setPointProfile(lightglue_config_.input_tensor_names[2], 256) ||
      !setPointProfile(lightglue_config_.input_tensor_names[3], 256)) {
    gLogError << "Failed to configure LightGlue dynamic shape profile (1..1024 points)" << std::endl;
    return false;
  }

  config->addOptimizationProfile(profile);

  auto constructed = construct_network(builder, network, config, parser);
  if (!constructed) {
    return false;
  }

  auto profile_stream = makeCudaStream();
  if (!profile_stream) {
    return false;
  }
  config->setProfileStream(*profile_stream);

  TensorRTUniquePtr<nvinfer1::IHostMemory> plan{builder->buildSerializedNetwork(*network, *config)};
  if (!plan) {
    return false;
  }

  runtime_ = TensorRTUniquePtr<nvinfer1::IRuntime>(nvinfer1::createInferRuntime(gLogger.getTRTLogger()));
  if (!runtime_) {
    return false;
  }

  engine_ = std::shared_ptr<nvinfer1::ICudaEngine>(runtime_->deserializeCudaEngine(plan->data(), plan->size()));
  if (!engine_) {
    return false;
  }

  save_engine();

  TRT_ASSERT(network->getNbInputs() == 4);
  keypoints_0_dims_ = network->getInput(0)->getDimensions();
  keypoints_1_dims_ = network->getInput(1)->getDimensions();
  descriptors_0_dims_ = network->getInput(2)->getDimensions();
  descriptors_1_dims_ = network->getInput(3)->getDimensions();
  assert(keypoints_0_dims_.d[1] == -1);
  assert(keypoints_1_dims_.d[1] == -1);
  assert(descriptors_0_dims_.d[1] == -1);
  assert(descriptors_1_dims_.d[1] == -1);
  return true;
}

bool SuperPointLightGlue::construct_network(TensorRTUniquePtr<nvinfer1::IBuilder> &builder, TensorRTUniquePtr<nvinfer1::INetworkDefinition> &network,
                                            TensorRTUniquePtr<nvinfer1::IBuilderConfig> &config, TensorRTUniquePtr<nvonnxparser::IParser> &parser) const {
  auto parsed = parser->parseFromFile(lightglue_config_.onnx_file.c_str(), static_cast<int>(gLogger.getReportableSeverity()));
  if (!parsed) {
    return false;
  }
  if (!setWorkspaceLimit(config.get(), 512U * 1024U * 1024U)) {
    gLogError << "Unable to set TensorRT workspace limit" << std::endl;
    return false;
  }
  config->setFlag(nvinfer1::BuilderFlag::kFP16);
  if (!enableDLA(builder.get(), config.get(), lightglue_config_.dla_core)) {
    gLogError << "Requested DLA core is unavailable" << std::endl;
    return false;
  }
  return true;
}

bool SuperPointLightGlue::infer(const Eigen::Matrix<float, 258, Eigen::Dynamic> &features0, const Eigen::Matrix<float, 258, Eigen::Dynamic> &features1,
                                Eigen::Matrix<int, Eigen::Dynamic, 2> &matches_index, Eigen::Matrix<float, Eigen::Dynamic, 1> &matches_score) {
  if (!context_) {
    context_ = TensorRTUniquePtr<nvinfer1::IExecutionContext>(engine_->createExecutionContext());
    if (!context_) {
      return false;
    }
  }

  if (features0.rows() != 258 || features1.rows() != 258 ||
      features0.cols() < 1 || features0.cols() > 1024 ||
      features1.cols() < 1 || features1.cols() > 1024) {
    gLogError << "LightGlue requires 1..1024 features per image (got "
              << features0.cols() << " and " << features1.cols() << ")" << std::endl;
    return false;
  }

#if NV_TENSORRT_MAJOR >= 10
  TRT_ASSERT(engine_->getNbIOTensors() == 5);
  if (!context_->setInputShape(lightglue_config_.input_tensor_names[0].c_str(), nvinfer1::Dims3(1, features0.cols(), 2)) ||
      !context_->setInputShape(lightglue_config_.input_tensor_names[1].c_str(), nvinfer1::Dims3(1, features1.cols(), 2)) ||
      !context_->setInputShape(lightglue_config_.input_tensor_names[2].c_str(), nvinfer1::Dims3(1, features0.cols(), 256)) ||
      !context_->setInputShape(lightglue_config_.input_tensor_names[3].c_str(), nvinfer1::Dims3(1, features1.cols(), 256))) {
    gLogError << "TensorRT rejected LightGlue input shapes" << std::endl;
    return false;
  }
  keypoints_0_dims_ = context_->getTensorShape(lightglue_config_.input_tensor_names[0].c_str());
  keypoints_1_dims_ = context_->getTensorShape(lightglue_config_.input_tensor_names[1].c_str());
  descriptors_0_dims_ = context_->getTensorShape(lightglue_config_.input_tensor_names[2].c_str());
  descriptors_1_dims_ = context_->getTensorShape(lightglue_config_.input_tensor_names[3].c_str());
#else
  TRT_ASSERT(engine_->getNbBindings() == 5);
  const int keypoints_0_index = engine_->getBindingIndex(lightglue_config_.input_tensor_names[0].c_str());
  const int keypoints_1_index = engine_->getBindingIndex(lightglue_config_.input_tensor_names[1].c_str());
  const int descriptors_0_index = engine_->getBindingIndex(lightglue_config_.input_tensor_names[2].c_str());
  const int descriptors_1_index = engine_->getBindingIndex(lightglue_config_.input_tensor_names[3].c_str());
  if (keypoints_0_index < 0 || keypoints_1_index < 0 || descriptors_0_index < 0 || descriptors_1_index < 0 ||
      !context_->setBindingDimensions(keypoints_0_index, nvinfer1::Dims3(1, features0.cols(), 2)) ||
      !context_->setBindingDimensions(keypoints_1_index, nvinfer1::Dims3(1, features1.cols(), 2)) ||
      !context_->setBindingDimensions(descriptors_0_index, nvinfer1::Dims3(1, features0.cols(), 256)) ||
      !context_->setBindingDimensions(descriptors_1_index, nvinfer1::Dims3(1, features1.cols(), 256))) {
    gLogError << "TensorRT rejected LightGlue input shapes" << std::endl;
    return false;
  }
  keypoints_0_dims_ = context_->getBindingDimensions(keypoints_0_index);
  keypoints_1_dims_ = context_->getBindingDimensions(keypoints_1_index);
  descriptors_0_dims_ = context_->getBindingDimensions(descriptors_0_index);
  descriptors_1_dims_ = context_->getBindingDimensions(descriptors_1_index);
#endif

  BufferManager buffers(engine_, 0, context_.get());

  TRT_ASSERT(lightglue_config_.input_tensor_names.size() == 4);
  if (!process_input(buffers, features0, features1)) {
    return false;
  }

#if NV_TENSORRT_MAJOR >= 10
  auto stream = makeCudaStream();
  if (!stream) return false;
  buffers.copyInputToDeviceAsync(*stream);
  if (!context_->enqueueV3(*stream)) return false;
  buffers.copyOutputToHostAsync(*stream);
  checkCuda(cudaStreamSynchronize(*stream), "cudaStreamSynchronize");
#else
  buffers.copyInputToDevice();
  if (!context_->executeV2(buffers.getDeviceBindings().data())) return false;
  buffers.copyOutputToHost();
#endif

  if (!process_output(buffers, matches_index, matches_score)) {
    return false;
  }

  return true;
}

bool SuperPointLightGlue::process_input(const BufferManager &buffers, const Eigen::Matrix<float, 258, Eigen::Dynamic> &features0, const Eigen::Matrix<float, 258, Eigen::Dynamic> &features1) {
  auto *keypoints_0_buffer = static_cast<float *>(buffers.getHostBuffer(lightglue_config_.input_tensor_names[0]));
  auto *keypoints_1_buffer = static_cast<float *>(buffers.getHostBuffer(lightglue_config_.input_tensor_names[1]));
  auto *descriptors_0_buffer = static_cast<float *>(buffers.getHostBuffer(lightglue_config_.input_tensor_names[2]));
  auto *descriptors_1_buffer = static_cast<float *>(buffers.getHostBuffer(lightglue_config_.input_tensor_names[3]));

  for (int colk0 = 0; colk0 < features0.cols(); ++colk0) {
    for (int rowk0 = 0; rowk0 < 2; ++rowk0) {
      keypoints_0_buffer[colk0 * 2 + rowk0] = features0(rowk0, colk0);
    }
  }

//  *keypoints_0_buffer = features0.data()[0];


  for (int colk1 = 0; colk1 < features1.cols(); ++colk1) {
    for (int rowk1 = 0; rowk1 < 2; ++rowk1) {
      keypoints_1_buffer[colk1 * 2 + rowk1] = features1(rowk1, colk1);
    }
  }

//  *keypoints_1_buffer = features1.data()[0];

  for (int cold0 = 0; cold0 < features0.cols(); ++cold0) {
    for (int rowd0 = 2; rowd0 < features0.rows(); ++rowd0) {
      descriptors_0_buffer[cold0 * 256 + (rowd0 - 2)] = features0(rowd0, cold0);
    }
  }

//  *descriptors_0_buffer = features0.data()[features0.cols() * 2];

  for (int cold1 = 0; cold1 < features1.cols(); ++cold1) {
    for (int rowd1 = 2; rowd1 < features1.rows(); ++rowd1) {
      descriptors_1_buffer[cold1 * 256 + (rowd1 - 2)] = features1(rowd1, cold1);
    }
  }

//  *descriptors_1_buffer = features1.data()[features1.cols() * 2];

  return true;
}

void filter_matches(const Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic> &scores, Eigen::Matrix<int, Eigen::Dynamic, 2> &matches_index, Eigen::Matrix<float, Eigen::Dynamic, 1> &matches_score,
                    float threshold = 0.1) {
  std::vector<std::pair<int, float>> row_max;
  row_max.resize(scores.rows());
  for (int row = 0; row < scores.rows(); ++row) {
    float max_value = -FLT_MAX;
    for (int col = 0; col < scores.cols(); ++col) {
      if (scores(row, col) > max_value) {
        row_max[row] = std::make_pair(col, scores(row, col));
        max_value = scores(row, col);
      }
    }
//            Eigen::MatrixXd::Index max_row, max_col;
//            float max_score = scores.block(row, 0, 1, scores.cols()).maxCoeff(&max_row, &max_col);
//            row_max[row] = std::make_pair(max_col, max_score);
  }

  std::vector<std::pair<int, float>> col_max;
  col_max.resize(scores.cols());

  for (int col = 0; col < scores.cols(); ++col) {
    float max_value = -FLT_MAX;
    for (int row = 0; row < scores.rows(); ++row) {
      if (scores(row, col) > max_value) {
        col_max[col] = std::make_pair(row, scores(row, col));
        max_value = scores(row, col);
      }
    }
//            Eigen::MatrixXd::Index max_row, max_col;
//            float max_score = scores.block(0, col, scores.rows(), 1).maxCoeff(&max_row, &max_col);
//            row_max[col] = std::make_pair(max_row, max_score);
  }
  std::vector<int> matches_index0_vec;
  std::vector<int> matches_index1_vec;
  std::vector<float> matches_score_vec;
  for (int row = 0; row < row_max.size(); ++row) {
    if (row == col_max[row_max[row].first].first) {
      float score_exp = std::exp(row_max[row].second);
      if (score_exp > threshold) {
        matches_index0_vec.push_back(row);
        matches_index1_vec.push_back(row_max[row].first);
        matches_score_vec.push_back(score_exp);
      }
    }
  }
  matches_index.resize(matches_index0_vec.size(), 2);
  matches_score.resize(matches_score_vec.size(), 1);
  for (int i = 0; i < matches_index0_vec.size(); ++i) {
    matches_index(i, 0) = matches_index0_vec[i];
    matches_index(i, 1) = matches_index1_vec[i];
    matches_score(i) = matches_score_vec[i];
  }
}

bool SuperPointLightGlue::process_output(const BufferManager &buffers, Eigen::Matrix<int, Eigen::Dynamic, 2> &matches_index, Eigen::Matrix<float, Eigen::Dynamic, 1> &matches_score) {
  auto *output_scores = static_cast<float *>(buffers.getHostBuffer(lightglue_config_.output_tensor_names[0]));
  int scores_rows = keypoints_0_dims_.d[1];
  int scores_cols = keypoints_1_dims_.d[1];
  Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic> scores_matrix;
  scores_matrix.resize(scores_rows, scores_cols);
  for (int row = 0; row < scores_rows; ++row) {
    for (int col = 0; col < scores_cols; ++col) {
      scores_matrix(row, col) = output_scores[row * scores_cols + col];
    }
  }
  filter_matches(scores_matrix, matches_index, matches_score);
  return true;
}

void SuperPointLightGlue::save_engine() {
  if (lightglue_config_.engine_file.empty()) return;
  if (engine_ != nullptr) {
    TensorRTUniquePtr<nvinfer1::IHostMemory> data(engine_->serialize());
    if (!data) return;
    std::ofstream file(lightglue_config_.engine_file, std::ios::binary);
    if (!file) return;
    file.write(reinterpret_cast<const char *>(data->data()), data->size());
  }
}

bool SuperPointLightGlue::deserialize_engine() {
  std::ifstream file(lightglue_config_.engine_file, std::ios::binary);
  if (!file) return false;
  file.seekg(0, std::ifstream::end);
  const auto end = file.tellg();
  if (end <= 0) return false;
  const auto size = static_cast<std::size_t>(end);
  std::vector<char> model_stream(size);
  file.seekg(0, std::ifstream::beg);
  if (!file.read(model_stream.data(), static_cast<std::streamsize>(size))) return false;
  runtime_ = TensorRTUniquePtr<nvinfer1::IRuntime>(nvinfer1::createInferRuntime(gLogger.getTRTLogger()));
  if (!runtime_) return false;
  engine_ = std::shared_ptr<nvinfer1::ICudaEngine>(runtime_->deserializeCudaEngine(model_stream.data(), size));
  return engine_ != nullptr;
}
