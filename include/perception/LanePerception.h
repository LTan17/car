#pragma once

#include <iostream>
#include <fstream>
#include <vector>
#include <memory>
#include <string>

#include <opencv2/opencv.hpp>
#include <NvInfer.h>
#include <cuda_runtime_api.h>

class TensorRTSegmentor
{
public:
    explicit TensorRTSegmentor(const std::string& engine_path);
    ~TensorRTSegmentor();

    cv::Mat Infer(const cv::Mat& input_image);

private:
    nvinfer1::IRuntime* runtime_ = nullptr;

    std::unique_ptr<nvinfer1::ICudaEngine> engine_;
    std::unique_ptr<nvinfer1::IExecutionContext> context_;

    cudaStream_t lane_stream = nullptr;

    static constexpr int INPUT_W = 640;
    static constexpr int INPUT_H = 384;
    static constexpr int NUM_CLASSES = 2;

    void* buffers_[2] = {nullptr, nullptr};

    int input_index_ = -1;
    int output_index_ = -1;

    size_t input_size_bytes_ = 0;
    size_t output_size_bytes_ = 0;

    float* host_input = nullptr;
    float* host_output = nullptr;

    void Preprocess(const cv::Mat& image);
    cv::Mat Postprocess(const cv::Size& original_size);
};