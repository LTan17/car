#ifndef CONTROL_H_
#define CONTROL_H_

#include <iostream>
#include <vector>
#include <opencv2/opencv.hpp>

using namespace std;
#define POS 0.45
#define HEIGHT 180
#define WIDTH 320
#define NUMBEROFCHECKPOINT 3

double Get_error(cv::Mat gray_image);
vector<u_int8_t> Get_Row(cv::Mat &gray_image, int row);
vector<u_int8_t> Get_Col(cv::Mat &gray_image, int col);
double Get_Angle(cv::Mat &gray_image);
double Get_Speed(double angle);
#endif
