#pragma once

#include <string>
#include <vector>

#include <opencv2/opencv.hpp>
#include <NvInfer.h>
#include <cuda_runtime_api.h>

struct Detection
{
    cv::Rect bbox;
    float conf;
    int class_id;
};

class SignDetector
{
public:
    explicit SignDetector(const std::string& engine_path);
    ~SignDetector();

    std::vector<Detection> detect(const cv::Mat& frame,
                                  cv::Mat* annotated_frame = nullptr);

private:
    nvinfer1::IRuntime* runtime{nullptr};

    nvinfer1::ICudaEngine* engine{nullptr};
    nvinfer1::IExecutionContext* context{nullptr};

    cudaStream_t sign_stream{nullptr};

    int input_binding_index{-1};
    int output_binding_index{-1};

    // enqueueV2 yêu cầu mảng con trỏ theo binding index.
    std::vector<void*> device_buffers;

    float* host_input{nullptr};
    float* host_output{nullptr};

    cv::Mat resized_img;
    cv::Mat rgb_img;
    cv::Mat float_img;

    static constexpr int INPUT_W = 640;
    static constexpr int INPUT_H = 640;
    static constexpr int INPUT_CHANNELS = 3;

    static constexpr int NUM_CLASSES = 9;
    static constexpr int NUM_BOXES = 25200;

    static constexpr int VALUES_PER_BOX = 5 + NUM_CLASSES; // 14

    static constexpr size_t INPUT_ELEMENTS =
        INPUT_CHANNELS * INPUT_W * INPUT_H;

    static constexpr size_t OUTPUT_ELEMENTS =
        NUM_BOXES * VALUES_PER_BOX;

    static constexpr size_t INPUT_SIZE =
        INPUT_ELEMENTS * sizeof(float);

    static constexpr size_t OUTPUT_SIZE =
        OUTPUT_ELEMENTS * sizeof(float);

    static constexpr float CONF_THRESHOLD = 0.1f;
    static constexpr float NMS_THRESHOLD = 0.45f;

    const std::vector<std::string> class_names = {
        "left",
        "no-left",
        "no-right",
        "no-straight",
        "parking",
        "straight",
        "traffic-light-green",
        "traffic-light-red",
        "traffic-light-yellow"
    };

    const std::vector<cv::Scalar> class_colors = {
        cv::Scalar(0, 0, 255),
        cv::Scalar(255, 0, 0),
        cv::Scalar(0, 255, 255),
        cv::Scalar(0, 255, 0),
        cv::Scalar(255, 0, 255),
        cv::Scalar(255, 255, 0),
        cv::Scalar(0, 200, 0),
        cv::Scalar(0, 0, 220),
        cv::Scalar(0, 200, 255)
    };

    std::vector<Detection> postprocessAndDraw(
        const cv::Mat& frame,
        const float* object_data,
        cv::Mat* annotated_frame
    );
};
