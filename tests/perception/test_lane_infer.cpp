#include "hardware/Camera.h"
#include "perception/LanePerception.h"

#include <iostream>
#include <opencv2/highgui.hpp>

int main(int argc, char** argv)
{
    const std::string enginePath = argc > 1 ? argv[1] : "../model/twin_v1.1.engine";

    Camera camera;
    if (!camera.Init())
    {
        std::cerr << "Camera init failed\n";
        return 1;
    }

    TensorRTSegmentor lane(enginePath);

    while (true)
    {
        cv::Mat frame;
        camera.GetFrame(frame);
        if (frame.empty())
        {
            std::cerr << "Empty camera frame\n";
            continue;
        }

        cv::Mat mask = lane.Infer(frame);

        cv::imshow("Lane Camera", frame);
        if (!mask.empty())
        {
            cv::imshow("Lane Mask", mask);
        }

        const int key = cv::waitKey(1);
        if (key == static_cast<int>('q') || key == 27)
        {
            break;
        }
    }

    cv::destroyAllWindows();
    return 0;
}
