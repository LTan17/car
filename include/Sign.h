#pragma once
#include <string>
#include <vector>
#include <opencv2/opencv.hpp>
#include <NvInfer.h>

struct Detection {
    cv::Rect bbox;
    float conf;
    int class_id;
};

class SignDetector
{
public:
  SignDetector(const std::string &engine_path);
  ~SignDetector();

  std::vector<Detection> detect(cv::Mat &frame);

private:
  nvinfer1::IRuntime *runtime{nullptr};
  nvinfer1::ICudaEngine *engine{nullptr};
  nvinfer1::IExecutionContext *context{nullptr};

  cudaStream_t sign_stream;

  void *device_buffers[2];

  float *host_input{nullptr};
  float *host_output{nullptr};

  cv::Mat resized_img;
  cv::Mat float_img;

  const int INPUT_W = 384;
  const int INPUT_H = 384;
  const int INPUT_SIZE = 3 * 384 * 384 * sizeof(float);

  const int OUTPUT_ELEMENTS = 7 * 3024;
  const int OUTPUT_SIZE = OUTPUT_ELEMENTS * sizeof(float);

  const int NUM_CLASSES = 7;
  const int NUM_BOXES = 3024;
  const float CONF_THRESHOLD = 0.7f;
  const float NMS_THRESHOLD = 0.35f;

  std::vector<std::string> class_names = {"A", "B", "C", "NoRight", "E", "F", "Straight"};
  std::vector<cv::Scalar> class_colors = {
      cv::Scalar(0, 0, 255),
      cv::Scalar(255, 0, 0),
      cv::Scalar(0, 255, 255),
      cv::Scalar(0, 255, 0)};
  std::vector<Detection> postprocessAndDraw(cv::Mat &frame, float *object_data);

};