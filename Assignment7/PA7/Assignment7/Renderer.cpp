//
// Created by goksu on 2/25/20.
//

#include <fstream>
#include "Scene.hpp"
#include "Renderer.hpp"

#include <thread> // 多线程核心库
#include <mutex>  // 互斥锁（保护进度更新）
#include <vector> // 存储线程对象
#include <cmath>  // 原有数学库
#include <cstdio> // 文件操作

#define MULTI_THREAD

inline float deg2rad(const float &deg) { return deg * M_PI / 180.0; }

const float EPSILON = 0.001; // 画面暗或者出现条纹可以增大容差

// The main render function. This where we iterate over all pixels in the image,
// generate primary rays and cast these rays into the scene. The content of the
// framebuffer is saved to a file.
#ifdef MULTI_THREAD
// 全局原子变量：已完成的渲染行数（原子操作，多线程无锁安全）
std::atomic<int> g_completed_rows(0);
// 全局互斥锁：仅保护UpdateProgress的控制台输出（细粒度锁）
std::mutex g_progress_mutex;

void Renderer::Render(const Scene &scene)
{
    // 1. 初始化帧缓冲区，大小=宽×高
    std::vector<Vector3f> framebuffer(scene.width * scene.height);
    // 光线生成核心参数（预计算，所有线程共享，只读无竞争）
    float scale = tan(deg2rad(scene.fov * 0.5));
    float imageAspectRatio = scene.width / (float)scene.height;
    Vector3f eye_pos(278, 273, -800);
    int spp = 16; // 每个像素的采样数
    std::cout << "SPP: " << spp << "\n";

    // 重置全局进度计数器（避免多次渲染时进度累加）
    g_completed_rows.store(0);

    // 2. 多线程配置：获取CPU核心数，作为线程数（负载均衡最优）
    int thread_count = std::thread::hardware_concurrency();
    // 兜底：若获取失败，默认开8线程
    if (thread_count == 0)
        thread_count = 8;
    std::cout << "Rendering with " << thread_count << " threads...\n";

    // 3. 定义线程执行的渲染任务函数（lambda表达式，捕获所需变量）
    // 每个线程负责渲染 [start_row, end_row) 范围内的行
    auto render_task = [&](int start_row, int end_row)
    {
        // 将spp个采样点拆分为 正方形网格（如spp=16->4*4）
        int step_num = sqrt(spp);
        float step = 1.0 / (step_num + 1);
        for (uint32_t j = start_row; j < end_row; ++j)
        { // 仅遍历分配的行
            for (uint32_t i = 0; i < scene.width; ++i)
            {
                // 多采样抗锯齿
                for (int k = 0; k < spp; ++k)
                {
                    // 计算当前像素在framebuffer中的索引（无竞争：行不重叠，索引唯一）
                    int m = j * scene.width + i;
                    // 生成主光线方向
                    float x = (2 * (i + step * (k % step_num + 1)) / (float)scene.width - 1) * imageAspectRatio * scale;
                    float y = (1 - 2 * (j + step * (k / step_num + 1)) / (float)scene.height) * scale;
                    Vector3f dir = normalize(Vector3f(-x, y, 1));

                    framebuffer[m] += scene.castRay(Ray(eye_pos, dir), 0) / spp;
                }
            }
            // 原子自增：当前行渲染完成，全局已完成行数+1（无锁，线程安全）
            int completed = ++g_completed_rows;
            // 计算全局进度：已完成行数 / 总渲染行数（唯一基准，平滑增长）
            float progress = (float)completed / scene.height;
            // 4. 线程安全的进度更新：仅加锁保护控制台输出（离开当前作用域失效，自动解锁）
            std::lock_guard<std::mutex> lock(g_progress_mutex);
            UpdateProgress(progress);
        }
    };

    // 5. 任务划分：将所有行均匀分配给thread_count个线程
    std::vector<std::thread> threads;
    int rows_per_thread = scene.height / thread_count;
    for (int t = 0; t < thread_count; ++t)
    {
        int start = t * rows_per_thread;
        // 最后一个线程处理剩余所有行（避免行遗漏）
        int end = (t == thread_count - 1) ? scene.height : (t + 1) * rows_per_thread;
        threads.emplace_back(render_task, start, end);
    }

    // 6. 等待所有线程执行完成（主线程阻塞，直到所有子线程结束）
    for (auto &th : threads)
    {
        th.join();
    }

    // 7. 所有线程渲染完成后，主线程统一将帧缓冲区写入文件（原有逻辑，无修改）
    UpdateProgress(1.f); // 进度拉满
    FILE *fp = fopen("binary.ppm", "wb");
    (void)fprintf(fp, "P6\n%d %d\n255\n", scene.width, scene.height);
    for (auto i = 0; i < scene.height * scene.width; ++i)
    {
        static unsigned char color[3];
        color[0] = (unsigned char)(255 * std::pow(clamp(0, 1, framebuffer[i].x), 0.6f));
        color[1] = (unsigned char)(255 * std::pow(clamp(0, 1, framebuffer[i].y), 0.6f));
        color[2] = (unsigned char)(255 * std::pow(clamp(0, 1, framebuffer[i].z), 0.6f));
        fwrite(color, 1, 3, fp);
    }
    fclose(fp);
}
#else
void Renderer::Render(const Scene &scene)
{
    std::vector<Vector3f> framebuffer(scene.width * scene.height);

    float scale = tan(deg2rad(scene.fov * 0.5));
    float imageAspectRatio = scene.width / (float)scene.height;
    Vector3f eye_pos(278, 273, -800);
    int m = 0;

    // change the spp value to change sample ammount
    int spp = 16;
    std::cout << "SPP: " << spp << "\n";
    for (uint32_t j = 0; j < scene.height; ++j)
    {
        for (uint32_t i = 0; i < scene.width; ++i)
        {
            // generate primary ray direction
            float x = (2 * (i + 0.5) / (float)scene.width - 1) *
                      imageAspectRatio * scale;
            float y = (1 - 2 * (j + 0.5) / (float)scene.height) * scale;

            Vector3f dir = normalize(Vector3f(-x, y, 1));
            for (int k = 0; k < spp; k++)
            {
                framebuffer[m] += scene.castRay(Ray(eye_pos, dir), 0) / spp;
            }
            m++;
        }
        UpdateProgress(j / (float)scene.height);
    }
    UpdateProgress(1.f);

    // save framebuffer to file
    FILE *fp = fopen("binary.ppm", "wb");
    (void)fprintf(fp, "P6\n%d %d\n255\n", scene.width, scene.height);
    for (auto i = 0; i < scene.height * scene.width; ++i)
    {
        static unsigned char color[3];
        color[0] = (unsigned char)(255 * std::pow(clamp(0, 1, framebuffer[i].x), 0.6f));
        color[1] = (unsigned char)(255 * std::pow(clamp(0, 1, framebuffer[i].y), 0.6f));
        color[2] = (unsigned char)(255 * std::pow(clamp(0, 1, framebuffer[i].z), 0.6f));
        fwrite(color, 1, 3, fp);
    }
    fclose(fp);
}
#endif
