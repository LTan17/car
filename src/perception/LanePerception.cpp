#include "perception/LanePerception.h"
#include "perception/TRTShared.h"

#include <cassert>
#include <chrono>
#include <iostream>
#include <stdexcept>

#define CHECK(status)                                              \
    do                                                             \
    {                                                              \
        const auto ret = (status);                                 \
        if (ret != cudaSuccess)                                    \
        {                                                          \
            std::cerr << "CUDA failure: "                          \
                      << cudaGetErrorString(ret)                    \
                      << " (" << static_cast<int>(ret) << ")"       \
                      << std::endl;                                 \
            std::abort();                                          \
        }                                                          \
    } while (0)

TensorRTSegmentor::TensorRTSegmentor(const std::string& engine_path)
{
    CHECK(cudaSetDeviceFlags(cudaDeviceMapHost));

    // Đọc TensorRT engine.
    std::ifstream file(
        engine_path,
        std::ios::binary | std::ios::ate
    );

    if (!file.good())
    {
        throw std::runtime_error(
            "Không thể đọc TensorRT engine: " + engine_path
        );
    }

    const std::streamsize engine_size = file.tellg();

    if (engine_size <= 0)
    {
        throw std::runtime_error(
            "TensorRT engine rỗng hoặc không hợp lệ"
        );
    }

    file.seekg(0, std::ios::beg);

    std::vector<char> model_stream(
        static_cast<size_t>(engine_size)
    );

    if (!file.read(model_stream.data(), engine_size))
    {
        throw std::runtime_error(
            "Không thể đọc đầy đủ TensorRT engine"
        );
    }

    file.close();

    // Giữ nguyên runtime dùng chung.
    runtime_ = TRTShared::getRuntime();

    if (runtime_ == nullptr)
    {
        throw std::runtime_error(
            "TRTShared::getRuntime() trả về nullptr"
        );
    }

    engine_.reset(
        runtime_->deserializeCudaEngine(
            model_stream.data(),
            model_stream.size()
        )
    );

    if (!engine_)
    {
        throw std::runtime_error(
            "Không thể deserialize TensorRT engine"
        );
    }

    context_.reset(engine_->createExecutionContext());

    if (!context_)
    {
        throw std::runtime_error(
            "Không thể tạo TensorRT execution context"
        );
    }

    CHECK(cudaStreamCreateWithFlags(
        &lane_stream,
        cudaStreamNonBlocking
    ));

    input_index_ = engine_->getBindingIndex("images");
    output_index_ = engine_->getBindingIndex("da");

    if (input_index_ < 0)
    {
        throw std::runtime_error(
            "Không tìm thấy TensorRT input binding tên 'images'"
        );
    }

    if (output_index_ < 0)
    {
        throw std::runtime_error(
            "Không tìm thấy TensorRT output binding tên 'da'"
        );
    }

    if (input_index_ >= 2 || output_index_ >= 2)
    {
        throw std::runtime_error(
            "Binding index vượt quá kích thước buffers_[2]"
        );
    }

    if (input_index_ == output_index_)
    {
        throw std::runtime_error(
            "Input và output có cùng binding index"
        );
    }

    const nvinfer1::Dims input_dims =
        engine_->getBindingDimensions(input_index_);

    const nvinfer1::Dims output_dims =
        engine_->getBindingDimensions(output_index_);

    std::cout << "TensorRT input binding index: "
              << input_index_ << "\n";

    std::cout << "TensorRT output binding index: "
              << output_index_ << "\n";

    std::cout << "Expected input shape: [1, 3, "
              << INPUT_H << ", " << INPUT_W << "]\n";

    std::cout << "Expected output shape: [1, "
              << NUM_CLASSES << ", "
              << INPUT_H << ", " << INPUT_W << "]\n";

    // Kiểm tra engine có đúng shape cố định hay không.
    if (input_dims.nbDims == 4)
    {
        const bool valid_input_shape =
            input_dims.d[0] == 1 &&
            input_dims.d[1] == 3 &&
            input_dims.d[2] == INPUT_H &&
            input_dims.d[3] == INPUT_W;

        if (!valid_input_shape)
        {
            throw std::runtime_error(
                "Input shape của engine không phải "
                "[1, 3, 384, 640]"
            );
        }
    }

    if (output_dims.nbDims == 4)
    {
        const bool valid_output_shape =
            output_dims.d[0] == 1 &&
            output_dims.d[1] == NUM_CLASSES &&
            output_dims.d[2] == INPUT_H &&
            output_dims.d[3] == INPUT_W;

        if (!valid_output_shape)
        {
            throw std::runtime_error(
                "Output shape của engine không phải "
                "[1, 2, 384, 640]"
            );
        }
    }

    input_size_bytes_ =
        static_cast<size_t>(1) *
        3 *
        INPUT_H *
        INPUT_W *
        sizeof(float);

    output_size_bytes_ =
        static_cast<size_t>(1) *
        NUM_CLASSES *
        INPUT_H *
        INPUT_W *
        sizeof(float);

    /*
     * Dùng mapped pinned host memory như code cũ.
     * TensorRT đọc/ghi trực tiếp qua device pointer ánh xạ.
     */
    CHECK(cudaHostAlloc(
        reinterpret_cast<void**>(&host_input),
        input_size_bytes_,
        cudaHostAllocMapped
    ));

    CHECK(cudaHostAlloc(
        reinterpret_cast<void**>(&host_output),
        output_size_bytes_,
        cudaHostAllocMapped
    ));

    CHECK(cudaHostGetDevicePointer(
        &buffers_[input_index_],
        host_input,
        0
    ));

    CHECK(cudaHostGetDevicePointer(
        &buffers_[output_index_],
        host_output,
        0
    ));
}

TensorRTSegmentor::~TensorRTSegmentor()
{
    if (lane_stream != nullptr)
    {
        cudaStreamDestroy(lane_stream);
        lane_stream = nullptr;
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

    buffers_[0] = nullptr;
    buffers_[1] = nullptr;

    context_.reset();
    engine_.reset();

    /*
     * Không destroy runtime_ ở đây.
     * runtime_ thuộc TRTShared và đang được dùng chung.
     */
    runtime_ = nullptr;
}

void TensorRTSegmentor::Preprocess(const cv::Mat& image)
{
    if (image.empty())
    {
        throw std::runtime_error("Ảnh đầu vào rỗng");
    }

    if (image.type() != CV_8UC3)
    {
        throw std::runtime_error("Ảnh đầu vào phải là CV_8UC3");
    }

    cv::Mat resized;
    if (image.cols == INPUT_W && image.rows == INPUT_H)
    {
        resized = image;
    }
    else
    {
        cv::resize(
            image,
            resized,
            cv::Size(INPUT_W, INPUT_H),
            0.0,
            0.0,
            cv::INTER_LINEAR
        );
    }

    cv::Mat rgb_float;

    cv::cvtColor(
        resized,
        rgb_float,
        cv::COLOR_BGR2RGB
    );

    rgb_float.convertTo(
        rgb_float,
        CV_32FC3,
        1.0 / 255.0
    );

    std::vector<cv::Mat> channels(3);

    const int area = INPUT_H * INPUT_W;

    channels[0] = cv::Mat(
        INPUT_H,
        INPUT_W,
        CV_32FC1,
        host_input
    );

    channels[1] = cv::Mat(
        INPUT_H,
        INPUT_W,
        CV_32FC1,
        host_input + area
    );

    channels[2] = cv::Mat(
        INPUT_H,
        INPUT_W,
        CV_32FC1,
        host_input + 2 * area
    );

    cv::split(rgb_float, channels);
}

cv::Mat TensorRTSegmentor::Postprocess(
    const cv::Size& original_size
)
{
    const int area = INPUT_H * INPUT_W;

    const float* class0 = host_output;
    const float* class1 = host_output + area;

    cv::Mat class0_mat(
        INPUT_H,
        INPUT_W,
        CV_32FC1,
        const_cast<float*>(class0)
    );

    cv::Mat class1_mat(
        INPUT_H,
        INPUT_W,
        CV_32FC1,
        const_cast<float*>(class1)
    );

    cv::Mat mask;

    cv::compare(
        class1_mat,
        class0_mat,
        mask,
        cv::CMP_GT
    );

    if (original_size.width == INPUT_W &&
        original_size.height == INPUT_H)
    {
        return mask.clone();
    }

    cv::Mat restored_mask;

    cv::resize(
        mask,
        restored_mask,
        original_size,
        0.0,
        0.0,
        cv::INTER_NEAREST
    );

    return restored_mask;
}

cv::Mat TensorRTSegmentor::Infer(
    const cv::Mat& input_image
)
{
    const auto start_pre =
        std::chrono::high_resolution_clock::now();

    Preprocess(input_image);

    const auto end_pre =
        std::chrono::high_resolution_clock::now();

    const auto start_infer =
        std::chrono::high_resolution_clock::now();

    const bool success = context_->enqueueV2(
        buffers_,
        lane_stream,
        nullptr
    );

    if (!success)
    {
        throw std::runtime_error(
            "TensorRT enqueueV2 failed"
        );
    }

    CHECK(cudaStreamSynchronize(lane_stream));

    const auto end_infer =
        std::chrono::high_resolution_clock::now();

    const auto start_post =
        std::chrono::high_resolution_clock::now();

    cv::Mat result =
        Postprocess(input_image.size());

    const auto end_post =
        std::chrono::high_resolution_clock::now();

    const double t_pre =
        std::chrono::duration<double, std::milli>(
            end_pre - start_pre
        ).count();

    const double t_infer =
        std::chrono::duration<double, std::milli>(
            end_infer - start_infer
        ).count();

    const double t_post =
        std::chrono::duration<double, std::milli>(
            end_post - start_post
        ).count();

    const double t_total =
        t_pre + t_infer + t_post;

    const double fps =
        t_total > 0.0
            ? 1000.0 / t_total
            : 0.0;

    // std::cout
    //     << "--------------------------------------------\n"
    //     << "[PROFILE] Preprocess  : "
    //     << t_pre << " ms\n"
    //     << "[PROFILE] Inference   : "
    //     << t_infer << " ms\n"
    //     << "[PROFILE] Postprocess : "
    //     << t_post << " ms\n"
    //     << "[PROFILE] Total E2E   : "
    //     << t_total << " ms ("
    //     << fps << " FPS)\n"
    //     << "--------------------------------------------"
    //     << std::endl;

    return result;
}
