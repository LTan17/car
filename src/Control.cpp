#include "Control.h"
#include <cmath>

using namespace std;
using Clock = chrono::steady_clock;

const double PI = 3.1416;

void draw_line(cv::Mat &gray_image, int x1, int y1, int x2, int y2, u_int8_t color_num = 100)
{
    cv::Point p1(x1, y1);
    cv::Point p2(x2, y2);
    cv::Scalar line_color(color_num);
    cv::line(gray_image, p1, p2, line_color, 1);
    return;
}

vector<u_int8_t> Get_Row(cv::Mat &gray_image, int row)
{
    u_int8_t *row_pointer = gray_image.ptr<u_int8_t>(row);
    vector<u_int8_t> ans(row_pointer, row_pointer + gray_image.cols);
    return ans;
}

vector<u_int8_t> Get_Col(cv::Mat &gray_image, int col)
{
    vector<u_int8_t> col_vector;
    col_vector.reserve(gray_image.rows);

    for (int y = 0; y < gray_image.rows; ++y)
    {
        col_vector.push_back(gray_image.at<u_int8_t>(y, col));
    }
    return col_vector;
}

double Get_Error(cv::Mat &gray_image, int checkpoint)
{
    u_int16_t thres = (u_int16_t)(gray_image.cols * POS);
    u_int16_t start = 0, end = 0;
    double error = -1;
    vector<u_int8_t> line = Get_Row(gray_image, checkpoint);

    for (int i = 0; i < gray_image.cols; i++)
    {
        if (line[i] == 255)
        {
            start = i;
            break;
        }
    }
    for (int i = gray_image.cols - 1; i > -1; i--)
    {
        if (line[i] == 255)
        {
            end = i;
            break;
        }
    }

    error = (double)(end + start) / 2 - thres;

    for (int i = start; i < end; i++)
    {
        gray_image.at<u_int8_t>(checkpoint, i) = 127;
    }
    return error;
}

double Angle_Error(double error, int checkpoint)
{
    double rad_angle = atan2(int(error), WIDTH - checkpoint);
    double angle = rad_angle * (180.0 / PI);
    return angle;
}

double Get_Angle(cv::Mat &gray_image)
{
    int number_checkpoint = NUMBEROFCHECKPOINT;
    static double old_angle = 0;
    static double alpha = 0.5;
    double angle = 0;
    int checkpoint_list[number_checkpoint] = {
        int(0.7 * gray_image.rows),
        int(0.75 * gray_image.rows),
        int(0.9 * gray_image.rows)};

    double error_list[number_checkpoint] = {
        Get_Error(gray_image, checkpoint_list[0]),
        Get_Error(gray_image, checkpoint_list[1]),
        Get_Error(gray_image, checkpoint_list[2])};

    double angle_error_list[number_checkpoint] = {
        Angle_Error(error_list[0], checkpoint_list[0]),
        Angle_Error(error_list[1], checkpoint_list[1]),
        Angle_Error(error_list[2], checkpoint_list[2])};

    double factor[number_checkpoint] = {0.2, 0.3, 0.5};
    for (int i = 0; i < number_checkpoint; i++)
    {
        angle += factor[i] * angle_error_list[i];
    }
    angle = alpha * angle + (1 - alpha) * old_angle;
    angle = max(-60.0, min(angle, 60.0));
    return angle;
}

double Get_Speed(double angle)
{
    double base_speed = 30;
    double angle_factor = 0.5;
    double speed = base_speed - angle_factor * abs(angle);
    if (speed < 5)
        speed = 5;
    if (speed > base_speed)
        speed = base_speed;
    return speed;
}
