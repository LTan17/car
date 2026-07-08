#include "Sign.h"
#include <iostream>
#include <fstream>
#include <cuda_runtime_api.h>
#include "TRTShared.h"

#define CHECK(status)                                          \
    do                                                         \
    {                                                          \
        auto ret = (status);                                   \
        if (ret != 0)                                          \
        {                                                      \
            std::cerr << "Cuda failure: " << ret << std::endl; \
            abort();                                           \
        }                                                      \
    } while (0)

SignDetector::SignDetector(const std::string &engine_path)
{
  std::ifstream file(engine_path, std::ios::binary);
  if (!file.good())
  {
    std::cerr << "Không tìm thấy file engine!" << std::endl;
    exit(1);
  }
  file.seekg(0, std::ios::end);
  size_t size = file.tellg();
  file.seekg(0, std::ios::beg);
  char *engine_data = new char[size];
  file.read(engine_data, size);
  file.close();

  runtime = TRTShared::getRuntime();
  engine = runtime->deserializeCudaEngine(engine_data, size);
  context = engine->createExecutionContext();

  cudaStreamCreateWithFlags(&sign_stream, cudaStreamNonBlocking);

  delete[] engine_data;

  CHECK(cudaHostAlloc((void **)&host_input, INPUT_SIZE, cudaHostAllocMapped));
  CHECK(cudaHostAlloc((void **)&host_output, OUTPUT_SIZE, cudaHostAllocMapped));

  CHECK(cudaHostGetDevicePointer(&device_buffers[0], host_input, 0));
  CHECK(cudaHostGetDevicePointer(&device_buffers[1], host_output, 0));

  resized_img.create(INPUT_H, INPUT_W, CV_8UC3);
  float_img.create(INPUT_H, INPUT_W, CV_32FC3);
}

SignDetector::~SignDetector()
{
  cudaFreeHost(host_input);
  cudaFreeHost(host_output);

  if (context)
    context->destroy();
  if (engine)
    engine->destroy();
  if (sign_stream)
    cudaStreamDestroy(sign_stream);
}

std::vector<Detection> SignDetector::detect(cv::Mat &frame)
{
  cv::cvtColor(frame, frame, cv::COLOR_BGR2RGB);
  cv::resize(frame, resized_img, cv::Size(INPUT_W, INPUT_H), 0, 0, cv::INTER_LINEAR);
  resized_img.convertTo(float_img, CV_32FC3, 1.0f / 255.0f);

  float *ptr = (float *)float_img.data;
  int vol_ch = INPUT_W * INPUT_H;
  for (int c = 0; c < 3; ++c)
  {
    for (int j = 0; j < vol_ch; ++j)
    {
      host_input[c * vol_ch + j] = ptr[j * 3 + c];
    }
  }

  context->enqueueV2(device_buffers, sign_stream, nullptr);
  cudaStreamSynchronize(sign_stream);

  return postprocessAndDraw(frame, host_output);
}

std::vector<Detection> SignDetector::postprocessAndDraw(cv::Mat &frame, float *object_data)
{
    std::vector<Detection> final_results; 

    std::vector<cv::Rect> tmp_boxes;
    std::vector<float> tmp_confidences;
    std::vector<int> tmp_class_ids;

    float x_scale = (float)frame.cols / INPUT_W;
    float y_scale = (float)frame.rows / INPUT_H;

    for (int i = 0; i < NUM_BOXES; ++i)
    {
        float max_score = 0.0f;
        int best_class_id = -1;

        for (int c = 0; c < NUM_CLASSES; ++c)
        {
            float score = object_data[(4 + c) * NUM_BOXES + i];
            if (score > max_score)
            {
                max_score = score;
                best_class_id = c;
            }
        }

        if (max_score > CONF_THRESHOLD)
        {
            float cx = object_data[0 * NUM_BOXES + i];
            float cy = object_data[1 * NUM_BOXES + i];
            float w = object_data[2 * NUM_BOXES + i];
            float h = object_data[3 * NUM_BOXES + i];

            int left = int((cx - 0.5 * w) * x_scale);
            int top = int((cy - 0.5 * h) * y_scale);
            int width = int(w * x_scale);
            int height = int(h * y_scale);

            tmp_boxes.push_back(cv::Rect(left, top, width, height));
            tmp_confidences.push_back(max_score);
            tmp_class_ids.push_back(best_class_id);
        }
    }

    std::vector<int> indices;
    cv::dnn::NMSBoxes(tmp_boxes, tmp_confidences, CONF_THRESHOLD, NMS_THRESHOLD, indices);

    for (int idx : indices)
    {
        Detection det;
        det.bbox = tmp_boxes[idx];
        det.conf = tmp_confidences[idx];
        det.class_id = tmp_class_ids[idx];
        final_results.push_back(det);

        cv::Scalar color = class_colors[det.class_id % class_colors.size()];

        cv::rectangle(frame, det.bbox, color, 2, cv::LINE_8);
        char label_buf[64];
        snprintf(label_buf, sizeof(label_buf), "%s %.2f", class_names[det.class_id].c_str(), det.conf);
        std::string label = label_buf;

        int baseLine;
        cv::Size label_size = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.5, 1, &baseLine);
        int y_text = std::max(det.bbox.y, label_size.height);

        cv::Rect bg_rect(det.bbox.x, y_text - label_size.height, label_size.width, label_size.height + baseLine);
        cv::rectangle(frame, bg_rect, color, cv::FILLED);
        
        cv::putText(frame, label, cv::Point(det.bbox.x, y_text), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 0), 1, cv::LINE_AA);
    }

    return final_results;
}
