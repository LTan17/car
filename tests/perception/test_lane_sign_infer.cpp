#include "control/LaneController.h"
#include "hardware/Camera.h"
#include "perception/LanePerception.h"
#include "perception/SignPerception.h"

#include <iostream>
#include <opencv2/highgui.hpp>

int main(int argc, char** argv)
{
    const std::string laneEnginePath = argc > 1 ? argv[1] : "../model/twin_v1.1.engine";
    const std::string signEnginePath = argc > 2 ? argv[2] : "../model/sign-yolov5n_v1.1.engine";

    Camera camera;
    if (!camera.Init())
    {
        std::cerr << "Camera init failed\n";
        return 1;
    }

    TensorRTSegmentor lane(laneEnginePath);
    SignDetector sign(signEnginePath);
    LaneController laneController;

    while (true)
    {
        cv::Mat frame;
        camera.GetFrame(frame);
        if (frame.empty())
        {
            std::cerr << "Empty camera frame\n";
            continue;
        }

        cv::Mat laneMask = lane.Infer(frame);
        const LaneController::Result laneResult = laneController.Process(laneMask);

        cv::Mat signAnnotated;
        const std::vector<Detection> detections = sign.detect(frame, &signAnnotated);
        if (signAnnotated.empty())
        {
            signAnnotated = frame;
        }

        std::cout << "lane valid=" << laneResult.valid
                  << " speed=" << laneResult.speedCms
                  << " angle=" << static_cast<int>(laneResult.angleDeg)
                  << " sign detections=" << detections.size()
                  << "\r" << std::flush;

        if (!laneMask.empty())
        {
            cv::imshow("Lane Mask", laneMask);
        }
        if (!laneResult.debugImage.empty())
        {
            cv::imshow("Lane Debug", laneResult.debugImage);
        }
        cv::imshow("Sign Debug", signAnnotated);

        const int key = cv::waitKey(1);
        if (key == static_cast<int>('q') || key == 27)
        {
            break;
        }
    }

    cv::destroyAllWindows();
    return 0;
}
