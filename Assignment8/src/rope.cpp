#include <iostream>
#include <vector>

#include "CGL/vector2D.h"

#include "mass.h"
#include "rope.h"
#include "spring.h"

namespace CGL
{

    Rope::Rope(Vector2D start, Vector2D end, int num_nodes, float node_mass, float k, vector<int> pinned_nodes)
    {
        // TODO (Part 1): Create a rope starting at `start`, ending at `end`, and containing `num_nodes` nodes.

        //        Comment-in this part when you implement the constructor
        //        for (auto &i : pinned_nodes) {
        //            masses[i]->pinned = true;
        //        }
        // 计算相邻质点的位置步长（均匀插值）
        Vector2D step = (end - start) / (num_nodes - 1);
        // 创建所有质点并初始化
        for (int i = 0; i < num_nodes; ++i)
        {
            Vector2D pos = start + i * step;
            Mass *m = new Mass(pos, node_mass, false);
            masses.push_back(m);
        }
        // 创建相邻质点间的弹簧
        for (int i = 0; i < num_nodes - 1; ++i)
        {
            Mass *m1 = masses[i];
            Mass *m2 = masses[i + 1];
            Spring *s = new Spring(m1, m2, k);
            springs.push_back(s);
        }
        // 标记固定质点
        for (auto &i : pinned_nodes)
        {
            if (i >= 0 && i < num_nodes)
            {
                masses[i]->pinned = true;
            }
        }
    }

    void Rope::simulateEuler(float delta_t, Vector2D gravity)
    {
        const float damping = 0.00005f; // 全局阻尼系数
        for (auto &s : springs)
        {
            // TODO (Part 2): Use Hooke's law to calculate the force on a node
            Mass *m1 = s->m1;
            Mass *m2 = s->m2;
            Vector2D dir = m1->position - m2->position;  // 弹簧方向向量（m1→m2的反方向）
            float curr_len = dir.norm();                 // 弹簧当前长度
            float delta_len = curr_len - s->rest_length; // 弹簧形变量（伸长为正，压缩为负）
            if (curr_len < 1e-6)
                curr_len = 1e-6;         // 避免除零错误
            Vector2D u = dir / curr_len; // 弹簧方向单位向量

            // 胡克定律计算弹力：大小k*delta_len，方向与形变量相反
            Vector2D force = -s->k * delta_len * u;

            // 弹力是相互作用力：m1受+force，m2受-force
            m1->forces += force;
            m2->forces -= force;
        }

        for (auto &m : masses)
        {
            if (!m->pinned)
            {
                // TODO (Part 2): Add the force due to gravity, then compute the new velocity and position
                // TODO (Part 2): Add global damping
                // 1. 加入重力：F_g = m*g（重力加速度g传入，已包含方向）
                Vector2D gravity_force = m->mass * gravity;
                m->forces += gravity_force;

                // 2. 牛顿第二定律计算加速度：a = F合 / m
                Vector2D a = m->forces / m->mass;

                // m->position += m->velocity * delta_t; // for explicit method

                // 3. 欧拉法更新速度：v_new = v_old + a*dt
                m->velocity += a * delta_t;

                // 4. 施加全局阻尼：降低速度，避免模拟发散
                m->velocity *= (1 - damping);

                // 5. 欧拉法更新位置：x_new = x_old + v_new*dt
                m->position += m->velocity * delta_t; // for semi-implicit method
            }

            // 重置质点受力：每帧计算完成后清零，避免力的累积
            m->forces = Vector2D(0, 0);
        }
    }

    void Rope::simulateVerlet(float delta_t, Vector2D gravity)
    {
        const float damping = 0.00005f; // 全局阻尼系数（保留原系数，不修改）
        for (auto &s : springs)
        {
            // TODO (Part 3): Simulate one timestep of the rope using explicit Verlet （solving constraints)
            Mass *m1 = s->m1;
            Mass *m2 = s->m2;
            // 跳过两端均固定的弹簧，无需约束求解
            if (m1->pinned && m2->pinned)
                continue;

            // 计算弹簧当前方向、长度及形变量
            Vector2D dir = m1->position - m2->position;
            float curr_len = dir.norm();
            // 避免除零错误，防止数值异常
            if (curr_len < 1e-6)
                curr_len = 1e-6;
            float delta_len = curr_len - s->rest_length; // 形变量=当前长度-原长
            Vector2D u = dir / curr_len;                 // 弹簧方向单位向量

            // 投影法修正质点位置（约束弹簧长度至原长）
            if (m1->pinned)
            {
                // 仅m2未固定，全部修正量作用于m2
                m2->position += u * delta_len;
            }
            else if (m2->pinned)
            {
                // 仅m1未固定，全部修正量作用于m1
                m1->position -= u * delta_len;
            }
            else
            {
                // 两端均未固定，均分修正量（保证受力平衡）
                m1->position -= u * delta_len * 0.5f;
                m2->position += u * delta_len * 0.5f;
            }
        }

        for (auto &m : masses)
        {
            if (!m->pinned)
            {
                Vector2D temp_position = m->position;
                // TODO (Part 3.1): Set the new position of the rope mass
                // TODO (Part 4): Add global Verlet damping
                // 牛顿第二定律求加速度：a = F合/m，合外力仅含重力（F=mg）
                Vector2D acceleration = gravity;
                // 基础Verlet位置更新公式：x(t+dt) = 2x(t) - x(t-dt) + a*dt²
                // 阻尼作用于位置差（替代速度），降低运动发散性
                m->position = temp_position + (1 - damping) * (temp_position - m->last_position) + acceleration * delta_t * delta_t;

                // 保存当前位置为下一帧的"前一位置"，完成Verlet迭代准备
                m->last_position = temp_position;
            }
        }
    }
}
