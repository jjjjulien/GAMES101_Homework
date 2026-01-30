#pragma once

#include "Object.hpp"
#include "Vector.hpp"

class Sphere : public Object
{
public:
    Sphere(const Vector3f &c, const float &r)
        : center(c), radius(r), radius2(r * r)
    {
    }

    bool intersect(const Vector3f &orig, const Vector3f &dir, float &tnear, uint32_t &, Vector2f &) const override
    {
        // analytic solution：解析解（球体是二次曲面，可通过二次方程求解求交）
        Vector3f L = orig - center;           // 光线原点到球心的向量
        float a = dotProduct(dir, dir);       // 二次方程系数a：光线方向的点积（单位向量时a=1）
        float b = 2 * dotProduct(dir, L);     // 二次方程系数b：2*光线方向·L
        float c = dotProduct(L, L) - radius2; // 二次方程系数c：L·L - 半径平方
        float t0, t1;                         // 二次方程的两个根（光线与球体的两个交点距离）
        if (!solveQuadratic(a, b, c, t0, t1))
            return false;
        // 处理交点有效性（t<0表示交点在光线原点后方，无实际意义）
        if (t0 < 0)
            t0 = t1;
        if (t0 < 0)
            return false;
        // 输出有效交点距离（光线原点到最近交点的距离）
        tnear = t0;
        return true;
    }

    void getSurfaceProperties(const Vector3f &P, const Vector3f &, const uint32_t &, const Vector2f &,
                              Vector3f &N, Vector2f &) const override
    {
        N = normalize(P - center);
    }

    Vector3f center;
    float radius, radius2;
};
