#pragma once

#include "Vector.hpp"
#include "global.hpp"

class Object
{
public:
    Object()
        : materialType(DIFFUSE_AND_GLOSSY), ior(1.3), Kd(0.8), Ks(0.2), diffuseColor(0.2), specularExponent(25)
    {
    }

    virtual ~Object() = default;

    virtual bool intersect(const Vector3f &, const Vector3f &, float &, uint32_t &, Vector2f &) const = 0;

    virtual void getSurfaceProperties(const Vector3f &, const Vector3f &, const uint32_t &, const Vector2f &, Vector3f &,
                                      Vector2f &) const = 0;

    virtual Vector3f evalDiffuseColor(const Vector2f &) const
    {
        return diffuseColor;
    }

    // material properties
    MaterialType materialType;
    float ior; // 折射率（仅反射 + 折射材质有效，如空气 = 1.0，玻璃 = 1.5，水 = 1.33）
    float Kd, Ks;
    Vector3f diffuseColor;
    float specularExponent; // 高光指数（控制高光区域的集中程度，值越大区域越小高光越锐利）
};
