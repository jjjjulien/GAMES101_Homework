//
// Created by LEI XU on 4/27/19.
//

#ifndef RASTERIZER_TEXTURE_H
#define RASTERIZER_TEXTURE_H
#include "global.hpp"
#include <eigen3/Eigen/Eigen>
#include <opencv2/opencv.hpp>
class Texture
{
private:
    cv::Mat image_data;

public:
    Texture(const std::string &name)
    {
        image_data = cv::imread(name);
        // 颜色空间转换：RGB → BGR（关键！适配OpenCV的存储规则）
        cv::cvtColor(image_data, image_data, cv::COLOR_RGB2BGR);
        width = image_data.cols;
        height = image_data.rows;
    }

    int width, height;

    Eigen::Vector3f getColor(float u, float v)
    {
        // 限制(u, v)坐标范围
        u = std::clamp(u, 0.0f, 1.0f);
        v = std::clamp(v, 0.0f, 1.0f);
        auto u_img = u * width;        // u∈[0,1] → 像素横坐标（0~width-1）列
        auto v_img = (1 - v) * height; // v∈[0,1] → 像素纵坐标（0~height-1）行
        auto color = image_data.at<cv::Vec3b>(v_img, u_img);
        return Eigen::Vector3f(color[0], color[1], color[2]);
    }

    Eigen::Vector3f getColorBilinear(float u, float v)
    {
        // 限制(u, v)坐标范围
        u = std::clamp(u, 0.0f, 1.0f);
        v = std::clamp(v, 0.0f, 1.0f);
        auto u_img = u * width;        // u∈[0,1] → 像素横坐标（0~width-1）列
        auto v_img = (1 - v) * height; // v∈[0,1] → 像素纵坐标（0~height-1）行

        float u0 = std::floor(u_img);
        float u1 = std::min(u0 + 1, float(width));
        float v0 = std::floor(v_img);
        float v1 = std::min(v0 + 1, float(height));

        // 插值权重计算（基于像素中心，确保s/t∈[0,1]）
        float s = u_img - u0; // 无需除法，因为u1-u0=1（相邻像素）
        float t = v_img - v0;

        // 采样四个相邻像素
        cv::Vec3b c00 = image_data.at<cv::Vec3b>(static_cast<int>(v0), static_cast<int>(u0));
        cv::Vec3b c10 = image_data.at<cv::Vec3b>(static_cast<int>(v0), static_cast<int>(u1));
        cv::Vec3b c01 = image_data.at<cv::Vec3b>(static_cast<int>(v1), static_cast<int>(u0));
        cv::Vec3b c11 = image_data.at<cv::Vec3b>(static_cast<int>(v1), static_cast<int>(u1));

        // 双线性插值
        // 第一步：U方向插值
        auto c0 = c00 * (1 - s) + c10 * s;
        auto c1 = c01 * (1 - s) + c11 * s;

        // 第二步：V方向插值
        auto color = c0 * (1 - t) + c1 * t;

        return Eigen::Vector3f(color[0], color[1], color[2]);
    }
};
#endif // RASTERIZER_TEXTURE_H
