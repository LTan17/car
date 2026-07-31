#include "perception/SignPerception.h"
#include "perception/TRTShared.h"

#include <chrono>
#include <iomanip>
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <numeric>
#include <stdexcept>
#include <cuda_runtime_api.h>


#define CHECK_CUDA(status)                                       \
    do                                                           \
    {                                                            \
        const cudaError_t ret = (status);                         \
        if (ret != cudaSuccess)                                   \
        {                                                        \
            std::cerr                                             \
                << "CUDA failure: "                               \
                << cudaGetErrorString(ret)                         \
                << " (" << static_cast<int>(ret) << ")"           \
                << std::endl;                                     \
            std::abort();                                         \
        }                                                        \
    } while (0)

namespace
{
size_t getVolume(const nvinfer1::Dims& dims)
{
    size_t volume = 1;

    for (int i = 0; i < dims.nbDims; ++i)
    {
        if (dims.d[i] <= 0)
        {
            throw std::runtime_error(
                "Engine chứa dimension động hoặc không hợp lệ."
            );
        }

        volume *= static_cast<size_t>(dims.d[i]);
    }

    return volume;
}

void printDims(const char* name, const nvinfer1::Dims& dims)
{
    std::cout << name << ": [";

    for (int i = 0; i < dims.nbDims; ++i)
    {
        std::cout << dims.d[i];

        if (i + 1 < dims.nbDims)
        {
            std::cout << ", ";
        }
    }

    std::cout << "]" << std::endl;
}
} // namespace

SignDetector::SignDetector(const std::string& engine_path)
{
    std::ifstream file(engine_path, std::ios::binary);

    if (!file.good())
    {
        throw std::runtime_error(
            "Không tìm thấy TensorRT engine: " + engine_path
        );
    }

    file.seekg(0, std::ios::end);
    const std::streamsize engine_size = file.tellg();
    file.seekg(0, std::ios::beg);

    if (engine_size <= 0)
    {
        throw std::runtime_error("File engine rỗng hoặc không hợp lệ.");
    }

    std::vector<char> engine_data(
        static_cast<size_t>(engine_size)
    );

    if (!file.read(engine_data.data(), engine_size))
    {
        throw std::runtime_error("Không đọc được file engine.");
    }

    file.close();

    runtime = TRTShared::getRuntime();

    if (runtime == nullptr)
    {
        throw std::runtime_error(
            "TRTShared::getRuntime() trả về nullptr."
        );
    }

    engine = runtime->deserializeCudaEngine(
        engine_data.data(),
        engine_data.size()
    );

    if (engine == nullptr)
    {
        throw std::runtime_error(
            "Không deserialize được TensorRT engine."
        );
    }

    context = engine->createExecutionContext();

    if (context == nullptr)
    {
        throw std::runtime_error(
            "Không tạo được TensorRT execution context."
        );
    }

    const int num_bindings = engine->getNbBindings();
    device_buffers.resize(num_bindings, nullptr);

    for (int i = 0; i < num_bindings; ++i)
    {
        const nvinfer1::Dims dims =
            engine->getBindingDimensions(i);

        if (engine->bindingIsInput(i))
        {
            input_binding_index = i;
            printDims("Input binding", dims);

            const size_t input_elements = getVolume(dims);

            if (input_elements != INPUT_ELEMENTS)
            {
                throw std::runtime_error(
                    "Input engine không phải 1x3x640x640."
                );
            }
        }
        else
        {
            output_binding_index = i;
            printDims("Output binding", dims);

            const size_t output_elements = getVolume(dims);

            if (output_elements != OUTPUT_ELEMENTS)
            {
                std::cerr
                    << "Output engine có "
                    << output_elements
                    << " phần tử, nhưng code mong đợi "
                    << OUTPUT_ELEMENTS
                    << " phần tử."
                    << std::endl;

                throw std::runtime_error(
                    "Output shape engine không phải "
                    "1x25200x14."
                );
            }
        }
    }

    if (input_binding_index < 0 || output_binding_index < 0)
    {
        throw std::runtime_error(
            "Không xác định được input/output binding."
        );
    }

    CHECK_CUDA(
        cudaStreamCreateWithFlags(
            &sign_stream,
            cudaStreamNonBlocking
        )
    );


    CHECK_CUDA(
        cudaHostAlloc(
            reinterpret_cast<void**>(&host_input),
            INPUT_SIZE,
            cudaHostAllocMapped
        )
    );

    CHECK_CUDA(
        cudaHostAlloc(
            reinterpret_cast<void**>(&host_output),
            OUTPUT_SIZE,
            cudaHostAllocMapped
        )
    );

    CHECK_CUDA(
        cudaHostGetDevicePointer(
            &device_buffers[input_binding_index],
            host_input,
            0
        )
    );

    CHECK_CUDA(
        cudaHostGetDevicePointer(
            &device_buffers[output_binding_index],
            host_output,
            0
        )
    );

    resized_img.create(INPUT_H, INPUT_W, CV_8UC3);
    rgb_img.create(INPUT_H, INPUT_W, CV_8UC3);
    float_img.create(INPUT_H, INPUT_W, CV_32FC3);

    std::cout
        << "SignDetector khởi tạo thành công."
        << std::endl;
}

SignDetector::~SignDetector()
{
    if (sign_stream != nullptr)
    {
        cudaStreamSynchronize(sign_stream);
    }

    if (host_input != nullptr)
    {
        cudaFreeHost(host_input);
        host_input = nullptr;
    }

    if (host_output != nullptr)
    {
        cudaFreeHost(host_output);
        host_output = nullptr;
    }

    if (context != nullptr)
    {
        context->destroy();
        context = nullptr;
    }

    if (engine != nullptr)
    {
        engine->destroy();
        engine = nullptr;
    }

    if (sign_stream != nullptr)
    {
        cudaStreamDestroy(sign_stream);
        sign_stream = nullptr;
    }
    runtime = nullptr;
}

std::vector<Detection> SignDetector::detect(
    const cv::Mat& frame,
    cv::Mat* annotated_frame
)
{
    using Clock = std::chrono::high_resolution_clock;

    if (frame.empty())
    {
        return {};
    }

    const auto total_start = Clock::now();

    // =====================================================
    // 1. PREPROCESS NHANH
    // =====================================================
    const auto preprocess_start = Clock::now();

    cv::Mat blob = cv::dnn::blobFromImage(
        frame,
        1.0f / 255.0f,                 // chuẩn hóa 0..255 -> 0..1
        cv::Size(INPUT_W, INPUT_H),    // resize 640x640
        cv::Scalar(),                  // không trừ mean
        true,                          // swapRB: BGR -> RGB
        false,                         // không crop
        CV_32F
    );

    // blob có layout NCHW: [1, 3, 640, 640]
    std::memcpy(
        host_input,
        blob.ptr<float>(),
        INPUT_SIZE
    );

    const auto preprocess_end = Clock::now();

    // =====================================================
    // 2. INFERENCE
    // =====================================================
    const auto inference_start = Clock::now();

    const bool enqueue_ok = context->enqueueV2(
        device_buffers.data(),
        sign_stream,
        nullptr
    );

    if (!enqueue_ok)
    {
        throw std::runtime_error(
            "TensorRT enqueueV2 thất bại."
        );
    }

    CHECK_CUDA(cudaStreamSynchronize(sign_stream));

    const auto inference_end = Clock::now();

    // =====================================================
    // 3. POSTPROCESS
    // =====================================================
    const auto postprocess_start = Clock::now();

    std::vector<Detection> detections =
        postprocessAndDraw(frame, host_output, annotated_frame);

    const auto postprocess_end = Clock::now();
    const auto total_end = Clock::now();

    const double preprocess_ms =
        std::chrono::duration<double, std::milli>(
            preprocess_end - preprocess_start
        ).count();

    const double inference_ms =
        std::chrono::duration<double, std::milli>(
            inference_end - inference_start
        ).count();

    const double postprocess_ms =
        std::chrono::duration<double, std::milli>(
            postprocess_end - postprocess_start
        ).count();

    const double total_ms =
        std::chrono::duration<double, std::milli>(
            total_end - total_start
        ).count();

    // std::cout
    //     << std::fixed
    //     << std::setprecision(2)
    //     << "[SignDetector] "
    //     << "Preprocess: " << preprocess_ms << " ms | "
    //     << "Inference: " << inference_ms << " ms | "
    //     << "Postprocess: " << postprocess_ms << " ms | "
    //     << "Total: " << total_ms << " ms"
    //     << std::endl;

    return detections;
}

std::vector<Detection> SignDetector::postprocessAndDraw(
    const cv::Mat& frame,
    const float* object_data,
    cv::Mat* annotated_frame
)
{
    std::vector<cv::Rect> candidate_boxes;
    std::vector<float> candidate_confidences;
    std::vector<int> candidate_class_ids;

    candidate_boxes.reserve(256);
    candidate_confidences.reserve(256);
    candidate_class_ids.reserve(256);

    /*
     * Code hiện tại dùng resize trực tiếp 640x640, không letterbox.
     * Vì vậy scale X và Y được tính riêng.
     */
    const float x_scale =
        static_cast<float>(frame.cols) / INPUT_W;

    const float y_scale =
        static_cast<float>(frame.rows) / INPUT_H;

    for (int i = 0; i < NUM_BOXES; ++i)
    {
        const float* prediction =
            object_data + i * VALUES_PER_BOX;

        const float objectness = prediction[4];

        if (objectness < CONF_THRESHOLD)
        {
            continue;
        }

        int best_class_id = -1;
        float best_class_score = 0.0f;

        for (int c = 0; c < NUM_CLASSES; ++c)
        {
            const float class_score = prediction[5 + c];

            if (class_score > best_class_score)
            {
                best_class_score = class_score;
                best_class_id = c;
            }
        }

        if (best_class_id < 0)
        {
            continue;
        }

        const float confidence =
            objectness * best_class_score;

        if (confidence < CONF_THRESHOLD)
        {
            continue;
        }

        const float cx = prediction[0];
        const float cy = prediction[1];
        const float width = prediction[2];
        const float height = prediction[3];

        const float x1_model = cx - width * 0.5f;
        const float y1_model = cy - height * 0.5f;
        const float x2_model = cx + width * 0.5f;
        const float y2_model = cy + height * 0.5f;

        int x1 = static_cast<int>(x1_model * x_scale);
        int y1 = static_cast<int>(y1_model * y_scale);
        int x2 = static_cast<int>(x2_model * x_scale);
        int y2 = static_cast<int>(y2_model * y_scale);

        x1 = std::clamp(x1, 0, frame.cols - 1);
        y1 = std::clamp(y1, 0, frame.rows - 1);
        x2 = std::clamp(x2, 0, frame.cols - 1);
        y2 = std::clamp(y2, 0, frame.rows - 1);

        const int box_width = x2 - x1;
        const int box_height = y2 - y1;

        if (box_width <= 0 || box_height <= 0)
        {
            continue;
        }

        candidate_boxes.emplace_back(
            x1,
            y1,
            box_width,
            box_height
        );

        candidate_confidences.push_back(confidence);
        candidate_class_ids.push_back(best_class_id);
    }

    std::vector<Detection> final_results;

    /*
     * Chạy NMS riêng cho từng class.
     *
     * Nếu chạy chung tất cả class, một box "left" có thể vô tình
     * loại box "no-left" nếu chúng chồng nhau.
     */
    for (int class_id = 0;
         class_id < NUM_CLASSES;
         ++class_id)
    {
        std::vector<cv::Rect> class_boxes;
        std::vector<float> class_scores;
        std::vector<int> original_indices;

        for (size_t i = 0;
             i < candidate_boxes.size();
             ++i)
        {
            if (candidate_class_ids[i] != class_id)
            {
                continue;
            }

            class_boxes.push_back(candidate_boxes[i]);
            class_scores.push_back(candidate_confidences[i]);
            original_indices.push_back(
                static_cast<int>(i)
            );
        }

        if (class_boxes.empty())
        {
            continue;
        }

        std::vector<int> kept_indices;

        cv::dnn::NMSBoxes(
            class_boxes,
            class_scores,
            CONF_THRESHOLD,
            NMS_THRESHOLD,
            kept_indices
        );

        for (const int local_index : kept_indices)
        {
            const int original_index =
                original_indices[local_index];

            Detection detection;
            detection.bbox =
                candidate_boxes[original_index];
            detection.conf =
                candidate_confidences[original_index];
            detection.class_id =
                candidate_class_ids[original_index];

            final_results.push_back(detection);
        }
    }

    /*
     * Sắp xếp detection có confidence cao trước.
     */
    std::sort(
        final_results.begin(),
        final_results.end(),
        [](const Detection& a, const Detection& b)
        {
            return a.conf > b.conf;
        }
    );

    cv::Mat* draw_frame = nullptr;
    if (annotated_frame != nullptr)
    {
        if (annotated_frame->empty() ||
            annotated_frame->size() != frame.size() ||
            annotated_frame->type() != frame.type())
        {
            *annotated_frame = frame.clone();
        }
        else
        {
            frame.copyTo(*annotated_frame);
        }
        draw_frame = annotated_frame;
    }

    if (draw_frame == nullptr)
    {
        return final_results;
    }

    for (const Detection& detection : final_results)
    {
        if (detection.class_id < 0 ||
            detection.class_id >=
                static_cast<int>(class_names.size()))
        {
            continue;
        }

        const cv::Scalar color =
            class_colors[
                detection.class_id %
                class_colors.size()
            ];

        cv::rectangle(
            *draw_frame,
            detection.bbox,
            color,
            2,
            cv::LINE_AA
        );

        char label_buffer[128];

        std::snprintf(
            label_buffer,
            sizeof(label_buffer),
            "%s %.1f%%",
            class_names[detection.class_id].c_str(),
            detection.conf * 100.0f
        );

        const std::string label(label_buffer);

        constexpr double font_scale = 0.4;
        constexpr int font_thickness = 1;
        constexpr int padding = 3;

        int baseline = 0;

        const cv::Size text_size = cv::getTextSize(
            label,
            cv::FONT_HERSHEY_SIMPLEX,
            font_scale,
            font_thickness,
            &baseline
        );

        /*
         * Mặc định đặt nhãn phía dưới box.
         */
        int text_x = detection.bbox.x;

        int text_y =
            detection.bbox.y +
            detection.bbox.height +
            text_size.height +
            padding;

        /*
         * Nếu hết chỗ phía dưới thì đặt phía trên.
         */
        if (text_y + baseline + padding >= draw_frame->rows)
        {
            text_y = std::max(
                text_size.height + padding,
                detection.bbox.y - padding
            );
        }

        text_x = std::clamp(
            text_x,
            0,
            std::max(
                0,
                draw_frame->cols -
                text_size.width -
                padding * 2
            )
        );

        const int background_top = std::max(
            0,
            text_y - text_size.height - padding
        );

        const int background_bottom = std::min(
            draw_frame->rows - 1,
            text_y + baseline + padding
        );

        const int background_right = std::min(
            draw_frame->cols - 1,
            text_x + text_size.width + padding * 2
        );

        cv::rectangle(
            *draw_frame,
            cv::Point(text_x, background_top),
            cv::Point(background_right, background_bottom),
            color,
            cv::FILLED
        );

        cv::putText(
            *draw_frame,
            label,
            cv::Point(text_x + padding, text_y),
            cv::FONT_HERSHEY_SIMPLEX,
            font_scale,
            cv::Scalar(0, 0, 0),
            font_thickness,
            cv::LINE_AA
        );
    }

    return final_results;
}
