// clang-format off
//
// Created by goksu on 4/6/19.
//

#include <algorithm>
#include <vector>
#include "rasterizer.hpp"
#include <opencv2/opencv.hpp>
#include <math.h>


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

rst::col_buf_id rst::rasterizer::load_colors(const std::vector<Eigen::Vector3f> &cols)
{
    auto id = get_next_id();
    col_buf.emplace(id, cols);

    return {id};
}

auto to_vec4(const Eigen::Vector3f& v3, float w = 1.0f)
{
    return Vector4f(v3.x(), v3.y(), v3.z(), w);
}

// 判断像素是否在三角形内
static bool insideTriangle(float x, float y, const Vector3f* _v)
{   
    // TODO : Implement this function to check if the point (x, y) is inside the triangle represented by _v[0], _v[1], _v[2]
    // 提取三角形三个顶点的x/y坐标（z坐标忽略，2D判断）
    float x0 = _v[0].x(), y0 = _v[0].y();
    float x1 = _v[1].x(), y1 = _v[1].y();
    float x2 = _v[2].x(), y2 = _v[2].y();

    // 计算三个叉乘（核心：判断向量的转向）
    // 叉乘1：V0V1 × V0P
    float cross0 = (x1 - x0) * (y - y0) - (y1 - y0) * (x - x0);
    // 叉乘2：V1V2 × V1P
    float cross1 = (x2 - x1) * (y - y1) - (y2 - y1) * (x - x1);
    // 叉乘3：V2V0 × V2P
    float cross2 = (x0 - x2) * (y - y2) - (y0 - y2) * (x - x2);

    // 判断三个叉乘是否同号（允许等于0，即点在边上也判定为内部）
    bool has_neg = (cross0 < 0) || (cross1 < 0) || (cross2 < 0);
    bool has_pos = (cross0 > 0) || (cross1 > 0) || (cross2 > 0);
    
    // 若不同时存在正负，则说明同号 → 点在三角形内
    return !(has_neg && has_pos);
}

static std::tuple<float, float, float> computeBarycentric2D(float x, float y, const Vector3f* v)
{
    float c1 = (x*(v[1].y() - v[2].y()) + (v[2].x() - v[1].x())*y + v[1].x()*v[2].y() - v[2].x()*v[1].y()) / (v[0].x()*(v[1].y() - v[2].y()) + (v[2].x() - v[1].x())*v[0].y() + v[1].x()*v[2].y() - v[2].x()*v[1].y());
    float c2 = (x*(v[2].y() - v[0].y()) + (v[0].x() - v[2].x())*y + v[2].x()*v[0].y() - v[0].x()*v[2].y()) / (v[1].x()*(v[2].y() - v[0].y()) + (v[0].x() - v[2].x())*v[1].y() + v[2].x()*v[0].y() - v[0].x()*v[2].y());
    float c3 = (x*(v[0].y() - v[1].y()) + (v[1].x() - v[0].x())*y + v[0].x()*v[1].y() - v[1].x()*v[0].y()) / (v[2].x()*(v[0].y() - v[1].y()) + (v[1].x() - v[0].x())*v[2].y() + v[0].x()*v[1].y() - v[1].x()*v[0].y());
    return {c1,c2,c3};
}

void rst::rasterizer::draw(pos_buf_id pos_buffer, ind_buf_id ind_buffer, col_buf_id col_buffer, Primitive type)
{
    auto& buf = pos_buf[pos_buffer.pos_id];
    auto& ind = ind_buf[ind_buffer.ind_id];
    auto& col = col_buf[col_buffer.col_id];

    float f1 = (50 - 0.1) / 2.0;
    float f2 = (-50 + -0.1) / 2.0;

    Eigen::Matrix4f mvp = projection * view * model;
    for (auto& i : ind)
    {
        Triangle t;
        Eigen::Vector4f v[] = {
                mvp * to_vec4(buf[i[0]], 1.0f),
                mvp * to_vec4(buf[i[1]], 1.0f),
                mvp * to_vec4(buf[i[2]], 1.0f)
        };
        //Homogeneous division
        for (auto& vec : v) {
            vec /= vec.w();
        }
        //Viewport transformation
        for (auto & vert : v)
        {
            vert.x() = 0.5*width*(vert.x()+1.0);
            vert.y() = 0.5*height*(vert.y()+1.0);
            vert.z() = vert.z() * f1 + f2;
        }

        for (int i = 0; i < 3; ++i)
        {
            t.setVertex(i, v[i].head<3>());
            t.setVertex(i, v[i].head<3>());
            t.setVertex(i, v[i].head<3>());
        }

        auto col_x = col[i[0]];
        auto col_y = col[i[1]];
        auto col_z = col[i[2]];

        t.setColor(0, col_x[0], col_x[1], col_x[2]);
        t.setColor(1, col_y[0], col_y[1], col_y[2]);
        t.setColor(2, col_z[0], col_z[1], col_z[2]);

        // rasterize_triangle(t);
        rasterize_triangle_msaa(t);
    }
}

//Screen space rasterization
void rst::rasterizer::rasterize_triangle(const Triangle& t) {
    auto v = t.toVector4();
    
    // TODO : Find out the bounding box of current triangle.
    // iterate through the pixel and find if the current pixel is inside the triangle
    // 步骤1：计算三角形的包围盒（最小/最大x/y），减少遍历范围
    int min_x = std::min({v[0].x(), v[1].x(), v[2].x()});
    int max_x = std::max({v[0].x(), v[1].x(), v[2].x()});
    int min_y = std::min({v[0].y(), v[1].y(), v[2].y()});
    int max_y = std::max({v[0].y(), v[1].y(), v[2].y()});

    // 步骤2：遍历包围盒内的所有像素
    for(int x = min_x; x <= max_x; ++x){
        for(int y = min_y; y <= max_y; ++y){
            // 步骤3：判断像素中心是否在三角形内（+0.5是关键！）
            if(insideTriangle(x+0.5, y+0.5, t.v)){
                // If so, use the following code to get the interpolated z value.
                // 步骤4：计算重心坐标，插值得到像素的深度值（z）
                auto[alpha, beta, gamma] = computeBarycentric2D(x+0.5, y+0.5, t.v);
                // 透视校正：齐次坐标的w分量倒数插值（解决透视投影下的插值偏差）
                float w_reciprocal = 1.0/(alpha / v[0].w() + beta / v[1].w() + gamma / v[2].w());
                // 插值计算z值（带透视校正）
                float z_interpolated = alpha * v[0].z() / v[0].w() + beta * v[1].z() / v[1].w() + gamma * v[2].z() / v[2].w();
                z_interpolated *= w_reciprocal;
                // TODO : set the current pixel (use the set_pixel function) to the color of the triangle (use getColor function) if it should be painted.
                // 深度测试，z是负值，保存在depth_buf时定义为距离为正值
                if(abs(z_interpolated) < depth_buf[get_index(x, y)]){
                    // 更新深度缓冲：当前像素的z值更小（更靠近相机），覆盖
                    depth_buf[get_index(x, y)] = abs(z_interpolated);
                     // 设置像素颜色：当前用三角形的颜色（可扩展为重心插值颜色）
                    Eigen::Vector3f point = Eigen::Vector3f(x, y, 1.0f), color = t.getColor();
                    set_pixel(point, color);
                }
            }
        }
    }
}

void rst::rasterizer::rasterize_triangle_msaa(const Triangle& t) {
    auto v = t.toVector4();
    
    // 步骤1：计算三角形包围盒
    int min_x = std::min({v[0].x(), v[1].x(), v[2].x()});
    int max_x = std::max({v[0].x(), v[1].x(), v[2].x()});
    int min_y = std::min({v[0].y(), v[1].y(), v[2].y()});
    int max_y = std::max({v[0].y(), v[1].y(), v[2].y()});

    // 步骤2：遍历包围盒内的每个像素
    for(int x = min_x; x <= max_x; ++x){
        for(int y = min_y; y <= max_y; ++y){
            // 步骤3：遍历当前像素的4个MSAA采样点
            for (int sample_id = 0; sample_id < MSAA_SAMPLE_NUM; sample_id++) {
                // 计算采样点的实际坐标（像素左上角 + 采样偏移）
                float sample_x = x + sample_offsets[sample_id].x();
                float sample_y = y + sample_offsets[sample_id].y();

                // 步骤4：判断采样点是否在三角形内
                if(insideTriangle(sample_x, sample_y, t.v)){
                    // 步骤5：计算重心坐标，插值采样点的深度值（带透视校正）
                    auto[alpha, beta, gamma] = computeBarycentric2D(sample_x, sample_y, t.v);
                    float w_reciprocal = 1.0/(alpha / v[0].w() + beta / v[1].w() + gamma / v[2].w());
                    float z_interpolated = alpha * v[0].z() / v[0].w() + beta * v[1].z() / v[1].w() + gamma * v[2].z() / v[2].w();
                    z_interpolated *= w_reciprocal;

                    // 步骤6：MSAA深度测试（采样点级深度缓冲）
                    int msaa_index = get_msaa_index(x, y, sample_id);
                    if(abs(z_interpolated) < msaa_depth_buf[msaa_index]){
                        // 更新采样点的深度和颜色
                        msaa_depth_buf[msaa_index] = abs(z_interpolated);
                        msaa_color_buf[msaa_index] = t.getColor();
                    }
                }
            }

            // 步骤7：解析MSAA缓冲区，计算当前像素的最终颜色（4个采样点加权平均）
            Eigen::Vector3f final_color = {0, 0, 0};
            int valid_sample_count = 0;
            for (int sample_id = 0; sample_id < MSAA_SAMPLE_NUM; sample_id++) {
                int msaa_index = get_msaa_index(x, y, sample_id);
                if (msaa_depth_buf[msaa_index] < std::numeric_limits<float>::infinity()) {
                    final_color += msaa_color_buf[msaa_index];
                    valid_sample_count++;
                }
            }
            // 加权平均：有效采样点颜色之和 / 总采样数
            if (valid_sample_count > 0) {
                final_color /= MSAA_SAMPLE_NUM;
                // 设置最终像素颜色（替换原有的直接赋值）
                Eigen::Vector3f point = Eigen::Vector3f(x, y, 1.0f);
                set_pixel(point, final_color);
            }
        }
    }
}

void rst::rasterizer::set_model(const Eigen::Matrix4f& m)
{
    model = m;
}

void rst::rasterizer::set_view(const Eigen::Matrix4f& v)
{
    view = v;
}

void rst::rasterizer::set_projection(const Eigen::Matrix4f& p)
{
    projection = p;
}

void rst::rasterizer::clear(rst::Buffers buff)
{
    if ((buff & rst::Buffers::Color) == rst::Buffers::Color)
    {
        std::fill(frame_buf.begin(), frame_buf.end(), Eigen::Vector3f{0, 0, 0});
        // 清空MSAA颜色缓冲
        std::fill(msaa_color_buf.begin(), msaa_color_buf.end(), Eigen::Vector3f{0, 0, 0});
    }
    if ((buff & rst::Buffers::Depth) == rst::Buffers::Depth)
    {
        std::fill(depth_buf.begin(), depth_buf.end(), std::numeric_limits<float>::infinity());
        // 清空MSAA深度缓冲（初始为无穷大）
        std::fill(msaa_depth_buf.begin(), msaa_depth_buf.end(), std::numeric_limits<float>::infinity());
    }
}

rst::rasterizer::rasterizer(int w, int h) : width(w), height(h)
{
    frame_buf.resize(w * h);
    depth_buf.resize(w * h);
    // 初始化MSAA缓冲区（4倍于原缓冲区）
    msaa_depth_buf.resize(w * h * MSAA_SAMPLE_NUM);
    msaa_color_buf.resize(w * h * MSAA_SAMPLE_NUM);
}

int rst::rasterizer::get_index(int x, int y)
{
    return (height-1-y)*width + x;
}

// 获取MSAA采样点的缓冲区索引（像素坐标x/y + 采样点编号sample_id）
int rst::rasterizer::get_msaa_index(int x, int y, int sample_id)
{
    return get_index(x, y) * MSAA_SAMPLE_NUM + sample_id;
}

void rst::rasterizer::set_pixel(const Eigen::Vector3f& point, const Eigen::Vector3f& color)
{
    //old index: auto ind = point.y() + point.x() * width;
    auto ind = (height-1-point.y())*width + point.x();
    frame_buf[ind] = color;

}

// clang-format on