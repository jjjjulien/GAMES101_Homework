//
// Created by goksu on 4/6/19.
//

#include <algorithm>
#include "rasterizer.hpp"
#include <opencv2/opencv.hpp>
#include <math.h>
#include <stdexcept>

rst::pos_buf_id rst::rasterizer::load_positions(const std::vector<Eigen::Vector3f> &positions)
{
    auto id = get_next_id();
    pos_buf.emplace(id, positions);

    return {id};
}

rst::ind_buf_id rst::rasterizer::load_indices(const std::vector<Eigen::Vector3i> &indices)
{
    auto id = get_next_id();
    ind_buf.emplace(id, indices);

    return {id};
}

// Bresenham's line drawing algorithm
// Bresenham 直线绘制算法
// Code taken from a stack overflow answer: https://stackoverflow.com/a/16405254
void rst::rasterizer::draw_line(Eigen::Vector3f begin, Eigen::Vector3f end)
{
    // 1. 提取直线起点/终点的x/y坐标（z坐标暂时忽略，2D直线绘制）
    auto x1 = begin.x();
    auto y1 = begin.y();
    auto x2 = end.x();
    auto y2 = end.y();

    Eigen::Vector3f line_color = {255, 255, 255}; // 直线颜色：白色

    // 2. Bresenham算法核心变量
    int x, y, dx, dy, dx1, dy1, px, py, xe, ye, i;

    dx = x2 - x1;
    dy = y2 - y1;
    dx1 = fabs(dx);
    dy1 = fabs(dy);
    px = 2 * dy1 - dx1;
    py = 2 * dx1 - dy1;

    // 3. 处理斜率绝对值≤1的情况（dx主导）
    if (dy1 <= dx1)
    {
        // 统一绘制方向：从左到右（避免x递减导致循环异常）
        if (dx >= 0)
        {
            x = x1;
            y = y1;
            xe = x2;
        }
        else
        {
            x = x2;
            y = y2;
            xe = x1;
        }

        Eigen::Vector3f point = Eigen::Vector3f(x, y, 1.0f);
        set_pixel(point, line_color); // 绘制起点
        for (i = 0; x < xe; i++)      // 逐像素绘制x方向
        {
            x = x + 1;
            if (px < 0) // 误差项未超界，仅x递增
            {
                px = px + 2 * dy1;
            }
            else // 误差项超界，y递增/递减
            {
                if ((dx < 0 && dy < 0) || (dx > 0 && dy > 0)) // 同方向
                {
                    y = y + 1;
                }
                else // 反方向
                {
                    y = y - 1;
                }
                px = px + 2 * (dy1 - dx1); // 更新误差项
            }
            //            delay(0);
            Eigen::Vector3f point = Eigen::Vector3f(x, y, 1.0f);
            set_pixel(point, line_color); // 绘制当前像素
        }
    }
    // 4. 处理斜率绝对值>1的情况（dy主导，逻辑对称）
    else
    {
        // 统一绘制方向：从下到上
        if (dy >= 0)
        {
            x = x1;
            y = y1;
            ye = y2;
        }
        else
        {
            x = x2;
            y = y2;
            ye = y1;
        }
        Eigen::Vector3f point = Eigen::Vector3f(x, y, 1.0f);
        set_pixel(point, line_color); // 绘制起点
        for (i = 0; y < ye; i++)      // 逐像素绘制y方向
        {
            y = y + 1;
            if (py <= 0) // 误差项未超界，仅y递增
            {
                py = py + 2 * dx1;
            }
            else // 误差项超界，x递增/递减
            {
                if ((dx < 0 && dy < 0) || (dx > 0 && dy > 0))
                {
                    x = x + 1;
                }
                else
                {
                    x = x - 1;
                }
                py = py + 2 * (dx1 - dy1);
            }
            //            delay(0);
            Eigen::Vector3f point = Eigen::Vector3f(x, y, 1.0f);
            set_pixel(point, line_color);
        }
    }
}

auto to_vec4(const Eigen::Vector3f &v3, float w = 1.0f)
{
    return Vector4f(v3.x(), v3.y(), v3.z(), w);
}

// 核心绘制函数：光栅化三角形（线框）
void rst::rasterizer::draw(rst::pos_buf_id pos_buffer, rst::ind_buf_id ind_buffer, rst::Primitive type)
{
    // 1. 仅支持三角形图元，否则抛异常
    if (type != rst::Primitive::Triangle)
    {
        throw std::runtime_error("Drawing primitives other than triangle is not implemented yet!");
    }
    // 2. 从缓冲区获取顶点和索引数据
    auto &buf = pos_buf[pos_buffer.pos_id];
    auto &ind = ind_buf[ind_buffer.ind_id];

    // 3. 深度值归一化参数（将z值映射到[-0.1, -50]范围）
    float f1 = (50 - 0.1) / 2.0;
    float f2 = (-50 + -0.1) / 2.0;

    // 4. 计算MVP矩阵（模型×视图×投影，顺序不可乱）
    Eigen::Matrix4f mvp = projection * view * model;
    // 5. 遍历所有三角形索引，逐个光栅化
    for (auto &i : ind)
    {
        Triangle t;

        // 6. 对三角形的3个顶点执行MVP变换
        Eigen::Vector4f v[] = {
            mvp * to_vec4(buf[i[0]], 1.0f),
            mvp * to_vec4(buf[i[1]], 1.0f),
            mvp * to_vec4(buf[i[2]], 1.0f)};

        // 7. 齐次坐标透视除法（将裁剪空间转换为NDC空间）
        for (auto &vec : v)
        {
            vec /= vec.w(); // w分量归一化，得到(x/w, y/w, z/w, 1)
        }

        // 8. NDC坐标转换为屏幕坐标（视口变换）
        for (auto &vert : v)
        {
            // x坐标：NDC(-1~1) → 屏幕(0~width)
            vert.x() = 0.5 * width * (vert.x() + 1.0);
            // y坐标：NDC(-1~1) → 屏幕(0~height)
            vert.y() = 0.5 * height * (vert.y() + 1.0);
            // z坐标：归一化到[0.1, 100]（深度缓冲用）
            vert.z() = vert.z() * f1 + f2;
        }

        // 9. 设置三角形顶点
        for (int i = 0; i < 3; ++i)
        {
            t.setVertex(i, v[i].head<3>()); // 取前3维（x/y/z）设置顶点
        }

        // 10. 设置三角形顶点颜色（红、绿、蓝）
        t.setColor(0, 255.0, 0.0, 0.0);
        t.setColor(1, 0.0, 255.0, 0.0);
        t.setColor(2, 0.0, 0.0, 255.0);

        rasterize_wireframe(t);
    }
}

// 光栅化三角形线框（绘制三条边）
void rst::rasterizer::rasterize_wireframe(const Triangle &t)
{
    draw_line(t.c(), t.a());
    draw_line(t.c(), t.b());
    draw_line(t.b(), t.a());
}

void rst::rasterizer::set_model(const Eigen::Matrix4f &m)
{
    model = m;
}

void rst::rasterizer::set_view(const Eigen::Matrix4f &v)
{
    view = v;
}

void rst::rasterizer::set_projection(const Eigen::Matrix4f &p)
{
    projection = p;
}

void rst::rasterizer::clear(rst::Buffers buff)
{
    // 清空颜色缓冲：填充黑色(0,0,0)
    if ((buff & rst::Buffers::Color) == rst::Buffers::Color)
    {
        std::fill(frame_buf.begin(), frame_buf.end(), Eigen::Vector3f{0, 0, 0});
    }
    // 清空深度缓冲：填充无穷大（表示初始时所有像素的深度为最远）
    if ((buff & rst::Buffers::Depth) == rst::Buffers::Depth)
    {
        std::fill(depth_buf.begin(), depth_buf.end(), std::numeric_limits<float>::infinity());
    }
}

rst::rasterizer::rasterizer(int w, int h) : width(w), height(h)
{
    frame_buf.resize(w * h);
    depth_buf.resize(w * h);
}

// 屏幕坐标：原点 (0,0) 在左下角
int rst::rasterizer::get_index(int x, int y)
{
    return (height - y) * width + x;
}

void rst::rasterizer::set_pixel(const Eigen::Vector3f &point, const Eigen::Vector3f &color)
{
    // 边界检查：像素超出屏幕范围则直接返回
    // old index: auto ind = point.y() + point.x() * width;
    if (point.x() < 0 || point.x() >= width ||
        point.y() < 0 || point.y() >= height)
        return;
    // 计算像素在缓冲中的索引
    auto ind = (height - point.y()) * width + point.x();
    // 设置帧缓冲的颜色
    frame_buf[ind] = color;
}
