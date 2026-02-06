#ifndef CGL_APPLICATION_H
#define CGL_APPLICATION_H

// STL
#include <algorithm>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

// libCGL
#include "CGL/CGL.h"
#include "CGL/osdtext.h"
#include "CGL/renderer.h"

#include "rope.h"

using namespace std;

namespace CGL
{

  struct AppConfig
  {
    AppConfig()
    {
      // Rope config variables
      mass = 1;
      ks = 100;

      // Environment variables
      gravity = Vector2D(0, -1);
      steps_per_frame = 64;
    }

    float mass;            // 每个质点的质量
    float ks;              // 弹簧的劲度系数（Hooke定律）
    float steps_per_frame; // 每个渲染帧执行的物理模拟步数
    Vector2D gravity;      // 2D重力向量（x=水平，y=竖直）
  };

  class Application : public Renderer
  {
  public:
    Application(AppConfig config);
    ~Application();

    // 必须实现的CGL渲染器虚函数（核心接口）
    void init();                     // 模拟+渲染的初始化（仅执行一次）
    void render();                   // 每帧渲染回调（核心：物理模拟+图形绘制）
    void resize(size_t w, size_t h); // 窗口大小变化时的回调

    std::string name();
    std::string info();

    // 交互式事件处理：键盘事件
    void keyboard_event(int key, int event, unsigned char mods);
    // void cursor_event(float x, float y); // 鼠标移动事件
    // void scroll_event(float offset_x, float offset_y); // 滚轮事件
    // void mouse_event(int key, int event, unsigned char mods); // 鼠标点击事件

  private:
    AppConfig config;

    Rope *ropeEuler;
    Rope *ropeVerlet;

    size_t screen_width;
    size_t screen_height;

  }; // class Application

} // namespace CGL

#endif // CGL_APPLICATION_H
