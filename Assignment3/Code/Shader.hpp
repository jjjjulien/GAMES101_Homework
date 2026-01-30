//
// Created by LEI XU on 4/27/19.
//

#ifndef RASTERIZER_SHADER_H
#define RASTERIZER_SHADER_H
#include <eigen3/Eigen/Eigen>
#include "Texture.hpp"

struct fragment_shader_payload
{
    fragment_shader_payload()
    {
        texture = nullptr;
    }

    fragment_shader_payload(const Eigen::Vector3f &col, const Eigen::Vector3f &nor, const Eigen::Vector2f &tc, Texture *tex) : color(col), normal(nor), tex_coords(tc), texture(tex) {}

    // 核心成员变量（片元着色器的输入数据）
    Eigen::Vector3f view_pos;   // 观察空间下的片元位置（用于光照计算）
    Eigen::Vector3f color;      // 片元的基础颜色（顶点插值后的颜色）
    Eigen::Vector3f normal;     // 片元的法向量（顶点法线插值后）
    Eigen::Vector2f tex_coords; // 片元的纹理坐标（uv，顶点纹理坐标插值后）
    Texture *texture;           // 纹理对象指针（用于纹理采样）
};

struct vertex_shader_payload
{
    Eigen::Vector3f position;
};

#endif // RASTERIZER_SHADER_H
