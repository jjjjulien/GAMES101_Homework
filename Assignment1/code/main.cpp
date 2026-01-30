#include "Triangle.hpp"
#include "rasterizer.hpp"
#include <eigen3/Eigen/Eigen>
#include <iostream>
#include <opencv2/opencv.hpp>

constexpr double MY_PI = 3.1415926;

Eigen::Matrix4f get_view_matrix(Eigen::Vector3f eye_pos)
{
    Eigen::Matrix4f view = Eigen::Matrix4f::Identity();

    Eigen::Matrix4f translate;
    translate << 1, 0, 0, -eye_pos[0],
        0, 1, 0, -eye_pos[1],
        0, 0, 1, -eye_pos[2],
        0, 0, 0, 1;

    view = translate * view;

    return view;
}

Eigen::Matrix4f get_model_matrix(float rotation_angle)
{
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();

    // TODO: Implement this function
    // Create the model matrix for rotating the triangle around the Z axis.
    // Then return it.
    // 把角度转成弧度制
    double radians = M_PI * rotation_angle / 180.0;
    Eigen::Matrix4f rotation;
    rotation << cos(radians), -sin(radians), 0, 0,
        sin(radians), cos(radians), 0, 0,
        0, 0, 1, 0,
        0, 0, 0, 1;
    model = rotation * model;
    return model;
}

Eigen::Matrix4f get_projection_matrix(float eye_fov, float aspect_ratio,
                                      float zNear, float zFar)
{
    // Students will implement this function

    Eigen::Matrix4f projection = Eigen::Matrix4f::Identity();

    // TODO: Implement this function
    // Create the projection matrix for the given parameters.
    // Then return it.
    // 步骤1：透视转正交矩阵（Perspective to Orthographic）
    Eigen::Matrix4f p2o;
    // zNear/zFar是相机到近/远裁剪面的距离（正值），实际在相机坐标系中为负值，故取反
    p2o << -zNear, 0, 0, 0,
        0, -zNear, 0, 0,
        0, 0, -(zNear + zFar), -(zNear * zFar),
        0, 0, 1, 0;

    // 步骤2：计算正交投影的视锥体边界
    float fovY_half = eye_fov / 2.0 * M_PI / 180.0;
    float top = tan(fovY_half) * zNear;
    float bottom = -top;
    float right = top * aspect_ratio;
    float left = -right;
    // 步骤3：正交投影矩阵（平移+缩放，将视锥体映射到NDC[-1,1]）
    Eigen::Matrix4f translate, scale, ortho;
    translate << 1, 0, 0, -(right + left) / 2,
        0, 1, 0, -(top + bottom) / 2,
        0, 0, 1, -((-zNear) + (-zFar)) / 2,
        0, 0, 0, 1;
    scale << 2 / (right - left), 0, 0, 0,
        0, 2 / (top - bottom), 0, 0,
        0, 0, 2 / ((-zNear) - (-zFar)), 0,
        0, 0, 0, 1;
    ortho = scale * translate;

    // 最终投影矩阵 = 正交投影 × 透视转正交 × 单位矩阵
    projection = ortho * p2o * projection;
    return projection;
}

// 绕任意过原点的轴的旋转变换矩阵
// 罗德里格斯旋转公式
Eigen::Matrix4f get_rotation(Vector3f axis, float angle)
{
    float alpha = angle * M_PI / 180.0;
    Eigen::Matrix3f I, N, rotation;
    Eigen::Vector3f n;
    // 将旋转轴单位化（关键！否则旋转会伴随缩放）
    axis.normalize();
    I = Eigen::Matrix3f::Identity();
    n << axis.x(), axis.y(), axis.z();
    N << 0, -n.z(), n.y(),
        n.z(), 0, -n.x(),
        -n.y(), n.x(), 0;
    rotation = cos(alpha) * I + (1 - cos(alpha)) * n * n.transpose() + sin(alpha) * N;

    // 将3×3旋转矩阵扩展为4×4齐次矩阵（兼容MVP变换）
    Eigen::Matrix4f R4 = Eigen::Matrix4f::Identity();
    R4.block<3, 3>(0, 0) = rotation; // 前3行前3列替换为3×3旋转矩阵
    return R4;
}

int main(int argc, const char **argv)
{
    float angle = 0;
    bool command_line = false;
    std::string filename = "output.png";

    if (argc >= 3)
    {
        command_line = true;
        angle = std::stof(argv[2]); // -r by default
        if (argc == 4)
        {
            filename = std::string(argv[3]);
        }
        // else
        //     return 0;
    }

    rst::rasterizer r(700, 700);

    Eigen::Vector3f eye_pos = {0, 0, 5};

    std::vector<Eigen::Vector3f> pos{{2, 0, -2}, {0, 2, -2}, {-2, 0, -2}};

    std::vector<Eigen::Vector3i> ind{{0, 1, 2}};

    auto pos_id = r.load_positions(pos);
    auto ind_id = r.load_indices(ind);

    int key = 0;
    int frame_count = 0;

    // ========== 模式1：命令行模式（非交互，直接保存图片） ==========
    if (command_line)
    {
        r.clear(rst::Buffers::Color | rst::Buffers::Depth);

        r.set_model(get_model_matrix(angle));
        r.set_view(get_view_matrix(eye_pos));
        r.set_projection(get_projection_matrix(45, 1, 0.1, 50));

        r.draw(pos_id, ind_id, rst::Primitive::Triangle);
        cv::Mat image(700, 700, CV_32FC3, r.frame_buffer().data());
        image.convertTo(image, CV_8UC3, 1.0f);

        cv::imwrite(filename, image);

        return 0;
    }

    // ========== 模式2：交互模式（键盘控制旋转） ==========
    while (key != 27)
    {
        r.clear(rst::Buffers::Color | rst::Buffers::Depth);

        r.set_model(get_model_matrix(angle));

        // 示例1：绕Z轴旋转30°（等价于原get_model_matrix(30)）
        // Eigen::Vector3f z_axis(0, 0, 1);
        // Eigen::Matrix4f model = get_rotation(z_axis, 30);
        // r.set_model(model);

        // 示例2：绕任意轴（如(1,1,0)）旋转45°
        // Eigen::Vector3f custom_axis(1, 1, 0);
        // Eigen::Matrix4f model = get_rotation(custom_axis, 45);
        // r.set_model(model);

        r.set_view(get_view_matrix(eye_pos));
        r.set_projection(get_projection_matrix(45, 1, 0.1, 50));

        r.draw(pos_id, ind_id, rst::Primitive::Triangle);

        cv::Mat image(700, 700, CV_32FC3, r.frame_buffer().data());
        image.convertTo(image, CV_8UC3, 1.0f);
        cv::imshow("image", image);
        key = cv::waitKey(10);

        std::cout << "frame count: " << frame_count++ << '\n';

        if (key == 'a')
        {
            angle += 10;
        }
        else if (key == 'd')
        {
            angle -= 10;
        }
    }

    return 0;
}
