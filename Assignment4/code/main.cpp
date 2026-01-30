#include <chrono>
#include <iostream>
#include <opencv2/opencv.hpp>

std::vector<cv::Point2f> control_points;

void mouse_handler(int event, int x, int y, int flags, void *userdata)
{
    if (event == cv::EVENT_LBUTTONDOWN && control_points.size() < 4)
    {
        std::cout << "Left button of the mouse is clicked - position (" << x << ", "
                  << y << ")" << '\n';
        control_points.emplace_back(x, y);
    }
}

void naive_bezier(const std::vector<cv::Point2f> &points, cv::Mat &window)
{
    auto &p_0 = points[0];
    auto &p_1 = points[1];
    auto &p_2 = points[2];
    auto &p_3 = points[3];

    for (double t = 0.0; t <= 1.0; t += 0.001)
    {
        auto point = std::pow(1 - t, 3) * p_0 + 3 * t * std::pow(1 - t, 2) * p_1 +
                     3 * std::pow(t, 2) * (1 - t) * p_2 + std::pow(t, 3) * p_3;

        window.at<cv::Vec3b>(point.y, point.x)[2] = 255; // 红色
    }
}

cv::Point2f recursive_bezier(const std::vector<cv::Point2f> &control_points, float t)
{
    // TODO: Implement de Casteljau's algorithm
    if (control_points.size() == 1)
    {
        return control_points[0];
    }
    std::vector<cv::Point2f> new_points;
    for (int i = 0; i < control_points.size() - 1; ++i)
    {
        cv::Point2f new_point = (1 - t) * control_points[i] + t * control_points[i + 1];
        new_points.push_back(new_point);
    }

    return recursive_bezier(new_points, t);
}

void bezier(const std::vector<cv::Point2f> &control_points, cv::Mat &window)
{
    // TODO: Iterate through all t = 0 to t = 1 with small steps, and call de Casteljau's recursive Bezier algorithm.
    for (float t = 0.0; t <= 1.0; t += 0.001)
    {
        cv::Point2f point = recursive_bezier(control_points, t);

        window.at<cv::Vec3b>(point.y, point.x)[1] = 255; // 绿色
    }
}

// 实现对Bézier曲线的反走样
void bezier_antialiasing(const std::vector<cv::Point2f> &control_points, cv::Mat &window)
{
    // 根据要求中的提示，每得到一个曲线上的点时，我们就根据它到自己周围的3×3个像素中心的距离d来为这些像素填色以达到平滑过渡的效果(每个像素的颜色是255*ratio，d的范围是[0,3/√2]，ratio的范围是[0,1]，那么ratio关于d的函数就是ratio=1-√2/3d)，重复计算的点就按照该点的颜色最大值算，这样就不会在线段中间出现暗点了
    for (float t = 0.0; t <= 1.0; t += 0.001)
    {
        cv::Point2f point = recursive_bezier(control_points, t);
        int x = point.x, y = point.y;
        for (int dx = -1; dx <= 1; ++dx)
        {
            for (int dy = -1; dy <= 1; ++dy)
            {
                int cur_x = x + dx + 0.5, cur_y = y + dy + 0.5;
                if (cur_x < 0 || cur_x >= 700 || cur_y < 0 || cur_y >= 700)
                    continue;
                float d = std::sqrt(std::pow(point.x - cur_x, 2) + std::pow(point.y - cur_y, 2));
                float radio = 1 - std::sqrt(2) * d / 3;
                window.at<cv::Vec3b>(cur_y, cur_x)[1] = std::fmax(255.f * radio, window.at<cv::Vec3b>(cur_y, cur_x)[1]);
            }
        }
    }
}

int main()
{
    cv::Mat window = cv::Mat(700, 700, CV_8UC3, cv::Scalar(0));
    cv::cvtColor(window, window, cv::COLOR_BGR2RGB);
    cv::namedWindow("Bezier Curve", cv::WINDOW_AUTOSIZE);

    cv::setMouseCallback("Bezier Curve", mouse_handler, nullptr);

    int key = -1;
    while (key != 27)
    {
        for (auto &point : control_points)
        {
            cv::circle(window, point, 3, {255, 255, 255}, 3);
        }

        if (control_points.size() == 4)
        {
            // naive_bezier(control_points, window);
            // bezier(control_points, window);
            bezier_antialiasing(control_points, window);

            cv::imshow("Bezier Curve", window);
            // cv::imwrite("my_bezier_curve.png", window);
            cv::imwrite("my_bezier_curve_antialiasing.png", window);
            key = cv::waitKey(0); // 程序暂停，直到用户按下任意按键才继续执行

            return 0;
        }

        cv::imshow("Bezier Curve", window);
        key = cv::waitKey(20);
    }

    return 0;
}
