#include <iostream>
#include <opencv2/opencv.hpp>

#include "global.hpp"
#include "rasterizer.hpp"
#include "Triangle.hpp"
#include "Shader.hpp"
#include "Texture.hpp"
#include "OBJ_Loader.h"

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

Eigen::Matrix4f get_model_matrix(float angle)
{
    Eigen::Matrix4f rotation;
    angle = angle * MY_PI / 180.f;
    rotation << cos(angle), 0, sin(angle), 0,
        0, 1, 0, 0,
        -sin(angle), 0, cos(angle), 0,
        0, 0, 0, 1;

    Eigen::Matrix4f scale;
    scale << 2.5, 0, 0, 0,
        0, 2.5, 0, 0,
        0, 0, 2.5, 0,
        0, 0, 0, 1;

    Eigen::Matrix4f translate;
    translate << 1, 0, 0, 0,
        0, 1, 0, 0,
        0, 0, 1, 0,
        0, 0, 0, 1;

    return translate * rotation * scale;
}

Eigen::Matrix4f get_projection_matrix(float eye_fov, float aspect_ratio, float zNear, float zFar)
{
    // TODO: Use the same projection matrix from the previous assignments
    Eigen::Matrix4f projection = Eigen::Matrix4f::Identity();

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

Eigen::Vector3f vertex_shader(const vertex_shader_payload &payload)
{
    return payload.position;
}

Eigen::Vector3f normal_fragment_shader(const fragment_shader_payload &payload)
{
    Eigen::Vector3f return_color = (payload.normal.head<3>().normalized() + Eigen::Vector3f(1.0f, 1.0f, 1.0f)) / 2.f;
    Eigen::Vector3f result;
    result << return_color.x() * 255, return_color.y() * 255, return_color.z() * 255;
    return result;
}

static Eigen::Vector3f reflect(const Eigen::Vector3f &vec, const Eigen::Vector3f &axis)
{
    auto costheta = vec.dot(axis);
    return (2 * costheta * axis - vec).normalized();
}

struct light
{
    Eigen::Vector3f position;
    Eigen::Vector3f intensity;
};

Eigen::Vector3f texture_fragment_shader(const fragment_shader_payload &payload)
{
    Eigen::Vector3f return_color = {0, 0, 0};
    if (payload.texture)
    {
        // TODO: Get the texture value at the texture coordinates of the current fragment
        // 获取材质颜色信息
        return_color = payload.texture->getColor(payload.tex_coords.x(), payload.tex_coords.y());
        // 双线性插值
        // return_color = payload.texture->getColorBilinear(payload.tex_coords.x(), payload.tex_coords.y());
    }
    Eigen::Vector3f texture_color;
    texture_color << return_color.x(), return_color.y(), return_color.z();

    // 材质参数（ka：环境光系数，kd：漫反射系数，ks：镜面反射系数）
    Eigen::Vector3f ka = Eigen::Vector3f(0.005, 0.005, 0.005);
    Eigen::Vector3f kd = texture_color / 255.f; // 材质颜色影响漫反射系数
    Eigen::Vector3f ks = Eigen::Vector3f(0.7937, 0.7937, 0.7937);

    // 光源位置和强度
    auto l1 = light{{20, 20, 20}, {500, 500, 500}};
    auto l2 = light{{-20, 20, 0}, {500, 500, 500}};
    std::vector<light> lights = {l1, l2};

    // 环境光强度、相机位置、高光指数
    Eigen::Vector3f amb_light_intensity{10, 10, 10};
    Eigen::Vector3f eye_pos{0, 0, 10};
    float p = 150;

    Eigen::Vector3f color = payload.color;
    Eigen::Vector3f point = payload.view_pos;
    Eigen::Vector3f normal = payload.normal;
    Eigen::Vector3f result_color = {0, 0, 0};

    // 环境光
    Eigen::Vector3f La = ka.cwiseProduct(amb_light_intensity);

    for (auto &light : lights)
    {
        // TODO: For each light source in the code, calculate what the *ambient*, *diffuse*, and *specular*
        // components are. Then, accumulate that result on the *result_color* object.
        Eigen::Vector3f l = (light.position - point).normalized();       // 光照方向
        Eigen::Vector3f v = (eye_pos - point).normalized();              // 观察方向
        Eigen::Vector3f h = (l + v).normalized();                        // 半程向量
        float r2 = (light.position - point).dot(light.position - point); // 光源距离平方
        // 漫反射
        Eigen::Vector3f Ld = kd.cwiseProduct(light.intensity / r2) * std::max(0.0f, normal.dot(l));
        // 高光
        Eigen::Vector3f Ls = ks.cwiseProduct(light.intensity / r2) * std::pow(std::max(0.0f, normal.dot(h)), p);
        result_color += La + Ld + Ls;
    }

    return result_color * 255.f;
}

Eigen::Vector3f phong_fragment_shader(const fragment_shader_payload &payload)
{
    // 材质参数（ka：环境光系数，kd：漫反射系数，ks：镜面反射系数）
    Eigen::Vector3f ka = Eigen::Vector3f(0.005, 0.005, 0.005);
    Eigen::Vector3f kd = payload.color; // 颜色在之前已经归一化了
    Eigen::Vector3f ks = Eigen::Vector3f(0.7937, 0.7937, 0.7937);

    // 光源位置和强度
    auto l1 = light{{20, 20, 20}, {500, 500, 500}};
    auto l2 = light{{-20, 20, 0}, {500, 500, 500}};
    std::vector<light> lights = {l1, l2};

    // 环境光强度、相机位置、高光指数
    Eigen::Vector3f amb_light_intensity{10, 10, 10};
    Eigen::Vector3f eye_pos{0, 0, 10};
    float p = 150;

    Eigen::Vector3f color = payload.color;
    Eigen::Vector3f point = payload.view_pos;
    Eigen::Vector3f normal = payload.normal;
    Eigen::Vector3f result_color = {0, 0, 0};

    // 环境光
    Eigen::Vector3f La = ka.cwiseProduct(amb_light_intensity);

    for (auto &light : lights)
    {
        // TODO: For each light source in the code, calculate what the *ambient*, *diffuse*, and *specular*
        // components are. Then, accumulate that result on the *result_color* object.
        Eigen::Vector3f l = (light.position - point).normalized();       // 光照方向
        Eigen::Vector3f v = (eye_pos - point).normalized();              // 观察方向
        Eigen::Vector3f h = (l + v).normalized();                        // 半程向量
        float r2 = (light.position - point).dot(light.position - point); // 光源距离平方
        // 漫反射
        Eigen::Vector3f Ld = kd.cwiseProduct(light.intensity / r2) * std::max(0.0f, normal.dot(l));
        // 高光
        Eigen::Vector3f Ls = ks.cwiseProduct(light.intensity / r2) * std::pow(std::max(0.0f, normal.dot(h)), p);
        result_color += La + Ld + Ls;
    }

    return result_color * 255.f;
}

// 高度图采样函数（归一化到[0,1]）
float sample_height(const fragment_shader_payload &payload, float u, float v)
{
    if (!payload.texture)
        return 0.0f;
    // 纹理坐标裁剪，避免越界
    u = std::clamp(u, 0.0f, 1.0f);
    v = std::clamp(v, 0.0f, 1.0f);
    // 高度图通常是灰度图，取RGB的L2长度作为高度
    Eigen::Vector3f color = payload.texture->getColor(u, v);
    return color.norm();
}

// 安全除法（避免除以0）
float safe_div(float a, float b)
{
    return (fabs(b) < 1e-6) ? 0.0f : a / b;
}

Eigen::Vector3f displacement_fragment_shader(const fragment_shader_payload &payload)
{

    Eigen::Vector3f ka = Eigen::Vector3f(0.005, 0.005, 0.005);
    Eigen::Vector3f kd = payload.color;
    Eigen::Vector3f ks = Eigen::Vector3f(0.7937, 0.7937, 0.7937);

    auto l1 = light{{20, 20, 20}, {500, 500, 500}};
    auto l2 = light{{-20, 20, 0}, {500, 500, 500}};

    std::vector<light> lights = {l1, l2};
    Eigen::Vector3f amb_light_intensity{10, 10, 10};
    Eigen::Vector3f eye_pos{0, 0, 10};

    float p = 150;

    Eigen::Vector3f color = payload.color;
    Eigen::Vector3f point = payload.view_pos;
    Eigen::Vector3f normal = payload.normal;

    float kh = 0.2, kn = 0.1;

    // TODO: Implement displacement mapping here
    // Let n = normal = (x, y, z)
    // Vector t = (x*y/sqrt(x*x+z*z),sqrt(x*x+z*z),z*y/sqrt(x*x+z*z))
    // Vector b = n cross product t
    // Matrix TBN = [t b n]
    // dU = kh * kn * (h(u+1/w,v)-h(u,v))
    // dV = kh * kn * (h(u,v+1/h)-h(u,v))
    // Vector ln = (-dU, -dV, 1)
    // Position p = p + kn * n * h(u,v)
    // Normal n = normalize(TBN * ln)
    // 1. 计算切线向量t
    float x = normal.x(), y = normal.y(), z = normal.z();
    float denom = sqrt(x * x + z * z);
    float t_x = x * y * safe_div(1.0f, denom);
    float t_y = denom;
    float t_z = z * y * safe_div(1.0f, denom);
    Eigen::Vector3f t(t_x, t_y, t_z);
    t.normalize();
    // 2. 计算副切线向量b（n × t）
    Vector3f b = normal.cross(t);
    b.normalize();
    // 3. 构建TBN矩阵（列优先）
    Eigen::Matrix3f TBN;
    TBN.col(0) = t;
    TBN.col(1) = b;
    TBN.col(2) = normal;
    // 4. 采样当前纹理坐标的高度
    float u = payload.tex_coords.x(), v = payload.tex_coords.y();
    float width = payload.texture->width, height = payload.texture->height;
    float h = sample_height(payload, u, v);
    // 5. 计算U/V方向的高度导数（1/w和1/h取纹理分辨率的倒数，这里用0.001近似）
    float du = 1 / width, dv = 1 / height;
    float h_du = sample_height(payload, u + du, v);
    float h_dv = sample_height(payload, u, v + dv);
    float dU = kh * kn * (h_du - h);
    float dV = kh * kn * (h_dv - h);
    // 6. 切线空间新法向量ln + 转换到观察空间
    Eigen::Vector3f ln(-dU, -dV, 1.0f);
    ln.normalize();
    // 沿法向量偏移位置（与凹凸贴图的区别就是这）
    point += (kn * normal * h);
    normal = (TBN * ln).normalized(); // 最终凹凸贴图修正后的法向量

    Eigen::Vector3f result_color = {0, 0, 0};

    // ========== 光照计算（复用Phong模型） ==========
    // 环境光
    Eigen::Vector3f La = ka.cwiseProduct(amb_light_intensity);
    for (auto &light : lights)
    {
        Eigen::Vector3f l = (light.position - point).normalized();       // 光照方向
        Eigen::Vector3f v = (eye_pos - point).normalized();              // 观察方向
        Eigen::Vector3f h = (l + v).normalized();                        // 半程向量
        float r2 = (light.position - point).dot(light.position - point); // 光源距离平方
        // 漫反射
        Eigen::Vector3f Ld = kd.cwiseProduct(light.intensity / r2) * std::max(0.0f, normal.dot(l));
        // 高光
        Eigen::Vector3f Ls = ks.cwiseProduct(light.intensity / r2) * std::pow(std::max(0.0f, normal.dot(h)), p);
        result_color += La + Ld + Ls;
    }

    return result_color * 255.f;
}

Eigen::Vector3f bump_fragment_shader(const fragment_shader_payload &payload)
{

    Eigen::Vector3f ka = Eigen::Vector3f(0.005, 0.005, 0.005);
    Eigen::Vector3f kd = payload.color;
    Eigen::Vector3f ks = Eigen::Vector3f(0.7937, 0.7937, 0.7937);

    auto l1 = light{{20, 20, 20}, {500, 500, 500}};
    auto l2 = light{{-20, 20, 0}, {500, 500, 500}};

    std::vector<light> lights = {l1, l2};
    Eigen::Vector3f amb_light_intensity{10, 10, 10};
    Eigen::Vector3f eye_pos{0, 0, 10};

    float p = 150;

    Eigen::Vector3f color = payload.color;
    Eigen::Vector3f point = payload.view_pos;
    Eigen::Vector3f normal = payload.normal;

    float kh = 0.2, kn = 0.1;

    // TODO: Implement bump mapping here
    // Let n = normal = (x, y, z)
    // Vector t = (x*y/sqrt(x*x+z*z),sqrt(x*x+z*z),z*y/sqrt(x*x+z*z))
    // Vector b = n cross product t
    // Matrix TBN = [t b n]
    // dU = kh * kn * (h(u+1/w,v)-h(u,v))
    // dV = kh * kn * (h(u,v+1/h)-h(u,v))
    // Vector ln = (-dU, -dV, 1)
    // Normal n = normalize(TBN * ln)
    // 1. 计算切线向量t
    float x = normal.x(), y = normal.y(), z = normal.z();
    float denom = sqrt(x * x + z * z);
    float t_x = x * y * safe_div(1.0f, denom);
    float t_y = denom;
    float t_z = z * y * safe_div(1.0f, denom);
    Eigen::Vector3f t(t_x, t_y, t_z);
    t.normalize();
    // 2. 计算副切线向量b（n × t）
    Vector3f b = normal.cross(t);
    b.normalize();
    // 3. 构建TBN矩阵（列优先）
    Eigen::Matrix3f TBN;
    TBN.col(0) = t;
    TBN.col(1) = b;
    TBN.col(2) = normal;
    // 4. 采样当前纹理坐标的高度
    float u = payload.tex_coords.x(), v = payload.tex_coords.y();
    float width = payload.texture->width, height = payload.texture->height;
    float h = sample_height(payload, u, v);
    // 5. 计算U/V方向的高度导数（1/w和1/h取纹理分辨率的倒数，这里用0.001近似）
    float du = 1 / width, dv = 1 / height;
    float h_du = sample_height(payload, u + du, v);
    float h_dv = sample_height(payload, u, v + dv);
    float dU = kh * kn * (h_du - h);
    float dV = kh * kn * (h_dv - h);
    // 6. 切线空间新法向量ln + 转换到观察空间
    Eigen::Vector3f ln(-dU, -dV, 1.0f);
    ln.normalize();
    Eigen::Vector3f new_normal = TBN * ln;
    new_normal.normalize(); // 最终凹凸贴图修正后的法向量

    Eigen::Vector3f result_color = new_normal;

    // ========== 光照计算（复用Phong模型） ==========
    // 环境光
    Eigen::Vector3f La = ka.cwiseProduct(amb_light_intensity);
    for (auto &light : lights)
    {
        Eigen::Vector3f l = (light.position - point).normalized();       // 光照方向
        Eigen::Vector3f v = (eye_pos - point).normalized();              // 观察方向
        Eigen::Vector3f h = (l + v).normalized();                        // 半程向量
        float r2 = (light.position - point).dot(light.position - point); // 光源距离平方
        // 漫反射
        Eigen::Vector3f Ld = kd.cwiseProduct(light.intensity / r2) * std::max(0.0f, normal.dot(l));
        // 高光
        Eigen::Vector3f Ls = ks.cwiseProduct(light.intensity / r2) * std::pow(std::max(0.0f, normal.dot(h)), p);
        result_color += La + Ld + Ls;
    }

    return result_color * 255.f;
}

int main(int argc, const char **argv)
{
    std::vector<Triangle *> TriangleList;

    float angle = 140.0;
    bool command_line = false;

    std::string filename = "output.png";
    objl::Loader Loader;
    std::string obj_path = "../Code/models/spot/";

    // Load .obj File
    bool loadout = Loader.LoadFile("../Code/models/spot/spot_triangulated_good.obj");
    for (auto mesh : Loader.LoadedMeshes)
    {
        // 每3个顶点组成一个三角形（.obj文件中三角化后，顶点按3个一组排列）
        for (int i = 0; i < mesh.Vertices.size(); i += 3)
        {
            Triangle *t = new Triangle();
            for (int j = 0; j < 3; j++)
            {
                t->setVertex(j, Vector4f(mesh.Vertices[i + j].Position.X, mesh.Vertices[i + j].Position.Y, mesh.Vertices[i + j].Position.Z, 1.0));
                t->setNormal(j, Vector3f(mesh.Vertices[i + j].Normal.X, mesh.Vertices[i + j].Normal.Y, mesh.Vertices[i + j].Normal.Z));
                t->setTexCoord(j, Vector2f(mesh.Vertices[i + j].TextureCoordinate.X, mesh.Vertices[i + j].TextureCoordinate.Y));
            }
            TriangleList.push_back(t);
        }
    }

    rst::rasterizer r(700, 700);

    auto texture_path = "hmap.jpg";
    r.set_texture(Texture(obj_path + texture_path));

    // 定义着色器函数对象（默认使用Phong光照着色器）
    std::function<Eigen::Vector3f(fragment_shader_payload)> active_shader = phong_fragment_shader;

    if (argc >= 2)
    {
        command_line = true;
        filename = std::string(argv[1]);

        if (argc == 3 && std::string(argv[2]) == "texture")
        {
            std::cout << "Rasterizing using the texture shader\n";
            active_shader = texture_fragment_shader;
            texture_path = "spot_texture.png";
            r.set_texture(Texture(obj_path + texture_path));
        }
        else if (argc == 3 && std::string(argv[2]) == "normal")
        {
            std::cout << "Rasterizing using the normal shader\n";
            active_shader = normal_fragment_shader;
        }
        else if (argc == 3 && std::string(argv[2]) == "phong")
        {
            std::cout << "Rasterizing using the phong shader\n";
            active_shader = phong_fragment_shader;
        }
        else if (argc == 3 && std::string(argv[2]) == "bump")
        {
            std::cout << "Rasterizing using the bump shader\n";
            active_shader = bump_fragment_shader;
        }
        else if (argc == 3 && std::string(argv[2]) == "displacement")
        {
            std::cout << "Rasterizing using the displacement shader\n";
            active_shader = displacement_fragment_shader;
        }
    }

    Eigen::Vector3f eye_pos = {0, 0, 10};

    r.set_vertex_shader(vertex_shader);
    r.set_fragment_shader(active_shader);

    int key = 0;
    int frame_count = 0;

    if (command_line)
    {
        r.clear(rst::Buffers::Color | rst::Buffers::Depth);
        r.set_model(get_model_matrix(angle));
        r.set_view(get_view_matrix(eye_pos));
        r.set_projection(get_projection_matrix(45.0, 1, 0.1, 50));

        r.draw(TriangleList);
        cv::Mat image(700, 700, CV_32FC3, r.frame_buffer().data());
        image.convertTo(image, CV_8UC3, 1.0f);
        cv::cvtColor(image, image, cv::COLOR_RGB2BGR);

        cv::imwrite(filename, image);

        return 0;
    }

    while (key != 27)
    {
        r.clear(rst::Buffers::Color | rst::Buffers::Depth);

        r.set_model(get_model_matrix(angle));
        r.set_view(get_view_matrix(eye_pos));
        r.set_projection(get_projection_matrix(45.0, 1, 0.1, 50));

        // r.draw(pos_id, ind_id, col_id, rst::Primitive::Triangle);
        r.draw(TriangleList);
        cv::Mat image(700, 700, CV_32FC3, r.frame_buffer().data());
        image.convertTo(image, CV_8UC3, 1.0f);
        cv::cvtColor(image, image, cv::COLOR_RGB2BGR);

        cv::imshow("image", image);
        cv::imwrite(filename, image);
        key = cv::waitKey(10);

        if (key == 'a')
        {
            angle -= 0.1;
        }
        else if (key == 'd')
        {
            angle += 0.1;
        }
    }
    for (auto t : TriangleList)
    {
        delete t;
    }
    TriangleList.clear();
    return 0;
}
