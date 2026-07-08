#pragma once
#include <iostream>
#include <fstream>
#include <vector>
#include <memory>
#include <opencv2/opencv.hpp>
#include <NvInfer.h>
#include <cuda_runtime_api.h>

class TensorRTSegmentor
{
public:
    TensorRTSegmentor(const std::string &engine_path);
    ~TensorRTSegmentor();
    cv::Mat Infer(const cv::Mat &input_image);

private:
    nvinfer1::IRuntime *runtime_;
    std::unique_ptr<nvinfer1::ICudaEngine> engine_;
    std::unique_ptr<nvinfer1::IExecutionContext> context_;

    cudaStream_t lane_stream;

    const int INPUT_W = 640;
    const int INPUT_H = 384;
    const int NUM_CLASSES = 2;

    void *buffers_[2];
    int input_index_;
    int output_index_;

    size_t input_size_bytes_;
    size_t output_size_bytes_;

    float *host_input, *host_output;

    static constexpr float MEAN_B = 63.72581F;
    static constexpr float MEAN_G = 80.04208F;
    static constexpr float MEAN_R = 79.5373F;

    void Preprocess(const cv::Mat &img);
    cv::Mat Postprocess(cv::Size original_size);
};
