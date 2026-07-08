#include "Lane.h"
#include "TRTShared.h"
#include <cassert>

#include <chrono> 
#include <iostream> 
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

TensorRTSegmentor::TensorRTSegmentor(const std::string &engine_path)
{
    cudaSetDeviceFlags(cudaDeviceMapHost);

    std::ifstream file(engine_path, std::ios::binary | std::ios::ate);
    if (!file.good())
    {
        throw std::runtime_error("Error reading engine file");
    }
    size_t size = file.tellg();
    file.seekg(0);
    std::vector<char> model_stream(size);
    file.read(model_stream.data(), size);
    file.close();

    runtime_ = TRTShared::getRuntime();
    engine_ = std::unique_ptr<nvinfer1::ICudaEngine>(runtime_->deserializeCudaEngine(model_stream.data(), size));
    context_ = std::unique_ptr<nvinfer1::IExecutionContext>(engine_->createExecutionContext());

    cudaStreamCreateWithFlags(&lane_stream, cudaStreamNonBlocking);

    input_index_ = engine_->getBindingIndex("input");
    output_index_ = engine_->getBindingIndex("logits");

    if (output_index_ == -1)
    {
        std::cerr << "Lỗi: Không tìm thấy Output tên là 'logits'" << std::endl;
    }

    if (input_index_ == -1)
    {
        std::cerr << "Lỗi: Không tìm thấy input tên là 'input'" << std::endl;
    }

    input_size_bytes_ = 1 * 3 * INPUT_H * INPUT_W * sizeof(float);
    output_size_bytes_ = 1 * NUM_CLASSES * INPUT_H * INPUT_W * sizeof(float);

    CHECK(cudaHostAlloc((void **)&host_input, input_size_bytes_, cudaHostAllocDefault));
    CHECK(cudaHostAlloc((void **)&host_output, output_size_bytes_, cudaHostAllocDefault));

    CHECK(cudaMalloc(&buffers_[input_index_], input_size_bytes_));
    CHECK(cudaMalloc(&buffers_[output_index_], output_size_bytes_));
    std::cout << "Input dtype: "
          << static_cast<int>(engine_->getBindingDataType(input_index_))
          << std::endl;

    std::cout << "Output dtype: "
          << static_cast<int>(engine_->getBindingDataType(output_index_))
          << std::endl;
}

TensorRTSegmentor::~TensorRTSegmentor()
{
    if (host_input)
    {
        CHECK(cudaFreeHost(host_input));
        host_input = nullptr;
    }

    if (host_output)
    {
        CHECK(cudaFreeHost(host_output));
        host_output = nullptr;
    }
    if (lane_stream) 
        cudaStreamDestroy(lane_stream);

    if (buffers_[input_index_])
    {
        CHECK(cudaFree(buffers_[input_index_]));
        buffers_[input_index_] = nullptr;
    }

    if (buffers_[output_index_])
    {
        CHECK(cudaFree(buffers_[output_index_]));
        buffers_[output_index_] = nullptr;
    }
}

void TensorRTSegmentor::Preprocess(const cv::Mat& image)
{
    if (image.empty())
    {
        throw std::runtime_error("Input image is empty");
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

    const int area = INPUT_H * INPUT_W;

    float* input_ptr = static_cast<float*>(host_input);

    float* channel_r = input_ptr;
    float* channel_g = input_ptr + area;
    float* channel_b = input_ptr + 2 * area;

    for (int y = 0; y < INPUT_H; ++y)
    {
        const cv::Vec3b* row = resized.ptr<cv::Vec3b>(y);

        for (int x = 0; x < INPUT_W; ++x)
        {
            const int index = y * INPUT_W + x;

            const float b = static_cast<float>(row[x][0]);
            const float g = static_cast<float>(row[x][1]);
            const float r = static_cast<float>(row[x][2]);

            channel_r[index] = r - MEAN_R;
            channel_g[index] = g - MEAN_G;
            channel_b[index] = b - MEAN_B;
        }
    }
}

cv::Mat TensorRTSegmentor::Postprocess(cv::Size original_size)
{
    const int area = INPUT_H * INPUT_W;

    const float* output_ptr =
        static_cast<const float*>(host_output);

    const float* class0 = output_ptr;
    const float* class1 = output_ptr + area;

    cv::Mat mask(INPUT_H, INPUT_W, CV_8UC1);

    for (int y = 0; y < INPUT_H; ++y)
    {
        uint8_t* mask_row = mask.ptr<uint8_t>(y);

        for (int x = 0; x < INPUT_W; ++x)
        {
            const int index = y * INPUT_W + x;

            const int predicted_class =
                class1[index] > class0[index] ? 1 : 0;

            mask_row[x] =
                predicted_class == 1 ? 255 : 0;
        }
    }

    if (original_size.width != INPUT_W ||
        original_size.height != INPUT_H)
    {
        cv::resize(
            mask,
            mask,
            original_size,
            0.0,
            0.0,
            cv::INTER_NEAREST
        );
    }

    return mask;
}

cv::Mat TensorRTSegmentor::Infer(const cv::Mat& input_image)
{
    // --- 1. Đo thời gian Tiền xử lý (Preprocess) ---
    auto start_pre = std::chrono::high_resolution_clock::now();
    
    Preprocess(input_image);
    
    auto end_pre = std::chrono::high_resolution_clock::now();

    // --- 2. Đo thời gian Chạy mô hình (Inference) ---
    auto start_infer = std::chrono::high_resolution_clock::now();

    CHECK(cudaMemcpyAsync(
        buffers_[input_index_],
        host_input,
        input_size_bytes_,
        cudaMemcpyHostToDevice,
        lane_stream
    ));

    bool ok = context_->enqueueV2(buffers_, lane_stream, nullptr);
    if (!ok)
    {
        throw std::runtime_error("TensorRT enqueueV2 failed");
    }

    CHECK(cudaMemcpyAsync(
        host_output,
        buffers_[output_index_],
        output_size_bytes_,
        cudaMemcpyDeviceToHost,
        lane_stream
    ));

    CHECK(cudaStreamSynchronize(lane_stream));
    
    auto end_infer = std::chrono::high_resolution_clock::now();

    // --- 3. Đo thời gian Hậu xử lý (Postprocess) ---
    auto start_post = std::chrono::high_resolution_clock::now();

    cv::Mat post = Postprocess(input_image.size());
    
    auto end_post = std::chrono::high_resolution_clock::now();

    // --- 4. Tính toán dung lượng thời gian (Đơn vị: mili giây - ms) ---
    double t_pre = std::chrono::duration<double, std::milli>(end_pre - start_pre).count();
    double t_infer = std::chrono::duration<double, std::milli>(end_infer - start_infer).count();
    double t_post = std::chrono::duration<double, std::milli>(end_post - start_post).count();
    double t_total = t_pre + t_infer + t_post;

    // --- 5. In kết quả ra Terminal ---
    std::cout << "--------------------------------------------\n"
              << "[PROFILE] Preprocess  : " << t_pre << " ms\n"
              << "[PROFILE] Inference   : " << t_infer << " ms\n"
              << "[PROFILE] Postprocess : " << t_post << " ms\n"
              << "[PROFILE] Total E2E   : " << t_total << " ms (" << 1000.0 / t_total << " FPS)\n"
              << "--------------------------------------------" << std::endl;

    return post;
}
