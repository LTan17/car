#include "hardware/Camera.h"
#include "perception/SignPerception.h"

#include <iostream>
#include <opencv2/highgui.hpp>

int main(int argc, char** argv)
{
    const std::string enginePath = argc > 1 ? argv[1] : "../model/sign-yolov5n_v1.1.engine";

    Camera camera;
    if (!camera.Init())
    {
        std::cerr << "Camera init failed\n";
        return 1;
    }

    SignDetector detector(enginePath);

    while (true)
    {
        cv::Mat frame;
        camera.GetFrame(frame);
        if (frame.empty())
        {
            std::cerr << "Empty camera frame\n";
            continue;
        }

        cv::Mat annotated;
        const std::vector<Detection> detections = detector.detect(frame, &annotated);
        if (annotated.empty())
        {
            annotated = frame;
        }

        std::cout << "Detections: " << detections.size() << "\r" << std::flush;
        cv::imshow("Sign Debug", annotated);

        const int key = cv::waitKey(1);
        if (key == static_cast<int>('q') || key == 27)
        {
            break;
        }
    }

    cv::destroyAllWindows();
    return 0;
}
