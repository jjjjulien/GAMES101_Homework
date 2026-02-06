#include <iostream>

#include "application.h"
#include "rope.h"

namespace CGL
{

  Application::Application(AppConfig config) { this->config = config; }

  Application::~Application() {}

  void Application::init()
  {
    // Enable anti-aliasing and circular points.
    glEnable(GL_LINE_SMOOTH);    // 线条抗锯齿
    glEnable(GL_POLYGON_SMOOTH); // 多边形抗锯齿
    glEnable(GL_POINT_SMOOTH);   // 点抗锯齿
    // 设置抗锯齿质量为最高（GL_NICEST），牺牲少量性能换取更好的视觉效果
    glHint(GL_LINE_SMOOTH_HINT, GL_NICEST);
    glHint(GL_POLYGON_SMOOTH_HINT, GL_NICEST);
    glHint(GL_POINT_SMOOTH_HINT, GL_NICEST);

    glPointSize(8);
    glLineWidth(4);

    glColor3f(1.0, 1.0, 1.0);
    // Create two ropes
    ropeEuler = new Rope(Vector2D(0, 200), Vector2D(-400, 200), 3, config.mass,
                         config.ks, {0});
    ropeVerlet = new Rope(Vector2D(0, 200), Vector2D(-400, 200), 3, config.mass,
                          config.ks, {0});
  }

  void Application::render()
  {
    // Simulation loops
    for (int i = 0; i < config.steps_per_frame; i++)
    {
      ropeEuler->simulateEuler(1 / config.steps_per_frame, config.gravity);
      ropeVerlet->simulateVerlet(1 / config.steps_per_frame, config.gravity);
    }
    // Rendering ropes
    Rope *rope;

    for (int i = 0; i < 2; i++)
    {
      if (i == 0)
      {
        glColor3f(0.0, 0.0, 1.0); // 欧拉法绳索：蓝色（RGB：0,0,1）
        rope = ropeEuler;
      }
      else
      {
        glColor3f(0.0, 1.0, 0.0); // 维尔莱法绳索：绿色（RGB：0,1,0）
        rope = ropeVerlet;
      }

      // 绘制绳索的质点：使用OpenGL的GL_POINTS模式，每个质点对应一个点
      glBegin(GL_POINTS);

      for (auto &m : rope->masses)
      {
        Vector2D p = m->position;
        glVertex2d(p.x, p.y);
      }

      glEnd();

      // 绘制绳索的弹簧：使用OpenGL的GL_LINES模式，每个弹簧对应一条线段
      glBegin(GL_LINES);

      for (auto &s : rope->springs)
      {
        Vector2D p1 = s->m1->position;
        Vector2D p2 = s->m2->position;
        glVertex2d(p1.x, p1.y);
        glVertex2d(p2.x, p2.y);
      }

      glEnd();

      glFlush();
    }
  }

  void Application::resize(size_t w, size_t h)
  {
    screen_width = w;
    screen_height = h;

    float half_width = (float)screen_width / 2;
    float half_height = (float)screen_height / 2;

    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(-half_width, half_width, -half_height, half_height, 1, 0);
  }

  void Application::keyboard_event(int key, int event, unsigned char mods)
  {
    switch (key)
    {
    case '-': // 按下减号键：每帧步数减半（最低为1，避免步数为0）
      if (config.steps_per_frame > 1)
      {
        config.steps_per_frame /= 2;
      }
      break;
    case '=': // 按下等号键（加号键）：每帧步数加倍，提升模拟精度
      config.steps_per_frame *= 2;
      break;
    }
  }

  string Application::name() { return "Rope Simulator"; }

  string Application::info()
  {
    ostringstream steps;
    steps << "Steps per frame: " << config.steps_per_frame;

    return steps.str();
  }
}
