//
// Created by Göksu Güvendiren on 2019-05-14.
//

#include "Scene.hpp"

void Scene::buildBVH()
{
    printf(" - Generating Scene BVH...\n\n");
    this->bvh = new BVHAccel(objects, 1, BVHAccel::SplitMethod::NAIVE);
}

Intersection Scene::intersect(const Ray &ray) const
{
    return this->bvh->Intersect(ray);
}

void Scene::sampleLight(Intersection &pos, float &pdf) const
{
    float emit_area_sum = 0;
    for (uint32_t k = 0; k < objects.size(); ++k)
    {
        if (objects[k]->hasEmit())
        {
            emit_area_sum += objects[k]->getArea();
        }
    }
    float p = get_random_float() * emit_area_sum;
    emit_area_sum = 0;
    for (uint32_t k = 0; k < objects.size(); ++k)
    {
        if (objects[k]->hasEmit())
        {
            emit_area_sum += objects[k]->getArea();
            if (p <= emit_area_sum)
            {
                objects[k]->Sample(pos, pdf);
                break;
            }
        }
    }
}

bool Scene::trace(
    const Ray &ray,
    const std::vector<Object *> &objects,
    float &tNear, uint32_t &index, Object **hitObject)
{
    *hitObject = nullptr;
    for (uint32_t k = 0; k < objects.size(); ++k)
    {
        float tNearK = kInfinity;
        uint32_t indexK;
        Vector2f uvK;
        if (objects[k]->intersect(ray, tNearK, indexK) && tNearK < tNear)
        {
            *hitObject = objects[k];
            tNear = tNearK;
            index = indexK;
        }
    }

    return (*hitObject != nullptr);
}

// Implementation of Path Tracing
Vector3f Scene::castRay(const Ray &ray, int depth) const
{
    // TODO Implement Path Tracing Algorithm here
    // shade (p, wo)
    //     sampleLight (inter , pdf_light )
    //     Get x, ws , NN , emit from inter
    //     Shoot a ray from p to x
    //     If the ray is not blocked in the middle
    //         L_dir = emit * eval(wo , ws , N) * dot(ws , N) * dot(ws , NN) / |x-p|^2 / pdf_light

    //     L_indir = 0.0
    //     Test Russian Roulette with probability RussianRoulette
    //     wi = sample (wo , N)
    //     Trace a ray r(p, wi)
    //     If ray r hit a non - emitting object at q
    //         L_indir = shade (q, wi) * eval (wo , wi , N) * dot(wi , N)m / pdf(wo , wi , N) / RussianRoulette

    //     Return L_dir + L_indir

    Intersection inter = Scene::intersect(ray); // 求交点
    if (!inter.happened)
        return Vector3f(); // 没有相交 直接返回
    if (inter.m->hasEmission())
        return inter.m->getEmission(); // 打到光源 直接返回光源颜色

    Vector3f l_dir(0, 0, 0), l_indir(0, 0, 0); // 直接光照和间接光照
    // 随机采样光源上一点
    Intersection lightPos;
    float lightPdf = 0.0f;
    sampleLight(lightPos, lightPdf);
    // 物体交点指向光源点的向量
    Vector3f obj2light = lightPos.coords - inter.coords;
    Vector3f obj2lightDir = obj2light.normalized();
    float dist = obj2light.norm();

    // 判断物体和光源之间是否有遮挡
    Ray obj2lightRay(inter.coords, obj2lightDir);
    Intersection check = Scene::intersect(obj2lightRay);
    // 没有遮挡则计算直接光照
    if (check.distance - dist > -EPSILON)
    {
        l_dir = lightPos.emit * inter.m->eval(ray.direction, obj2lightDir, inter.normal) * dotProduct(obj2lightDir, inter.normal) * dotProduct(-obj2lightDir, lightPos.normal) / dist / lightPdf;
    }

    // 俄罗斯轮盘赌判断是否继续
    if (get_random_float() > RussianRoulette)
        return l_dir;
    // 随机采样一个出射方向
    Vector3f obj2objDir = inter.m->sample(ray.direction, inter.normal).normalized();
    Ray obj2objRay(inter.coords, obj2objDir);
    Intersection objInter = Scene::intersect(obj2objRay);
    // 判断是否是不发光物体
    if (objInter.happened && !objInter.m->hasEmission())
    {
        float pdf = inter.m->pdf(ray.direction, obj2objDir, inter.normal);
        l_indir = castRay(obj2objRay, depth + 1) * inter.m->eval(ray.direction, obj2objDir, inter.normal) * dotProduct(obj2objDir, inter.normal) / pdf / RussianRoulette;
    }
    return l_dir + l_indir;
}

// Vector3f Scene::castRay(const Ray &ray, int depth) const
// {
//     Intersection inter = Scene::intersect(ray);
//     // 1. 未命中任何物体，返回黑色（或背景色，根据需求调整）
//     if (!inter.happened)
//         return Vector3f(0.0f, 0.0f, 0.0f);
//     // 2. 命中光源，直接返回光源的发射颜色（终止递归）
//     if (inter.m->hasEmission())
//         return inter.m->getEmission();

//     Vector3f l_dir(0, 0, 0), l_indir(0, 0, 0);
//     Intersection lightPos;
//     float lightPdf = 0.0f;
//     // 采样光源上的一点，获取光源位置、法向量、发射颜色、PDF
//     sampleLight(lightPos, lightPdf);
//     // 物体交点到光源采样点的向量
//     Vector3f obj2light = lightPos.coords - inter.coords;
//     float dist_sq = dotProduct(obj2light, obj2light); // 距离的平方（优化：避免开方）
//     float dist = sqrt(dist_sq);                       // 实际距离（用于遮挡判断）
//     Vector3f obj2lightDir = obj2light.normalized();   // 物体指向光源的单位向量

//     // ------------------------ 修复问题2：光线原点偏移，避免自相交 ------------------------
//     Vector3f ray_origin = inter.coords + inter.normal * EPSILON;
//     // 物体到光源的检测光线（偏移原点）
//     Ray obj2lightRay(ray_origin, obj2lightDir);
//     Intersection check = Scene::intersect(obj2lightRay);

//     // ------------------------ 修复问题1+4：直接光照计算（平方反比+非负点积） ------------------------
//     // 遮挡判断：检测光线命中，且命中距离与实际距离误差在EPSILON内（无遮挡）
//     if (check.happened && fabs(dist - check.distance) < EPSILON)
//     {
//         // 计算两个非负点积，避免负光照
//         float dot_obj = std::max(0.0f, dotProduct(obj2lightDir, inter.normal));
//         float dot_light = std::max(0.0f, dotProduct(-obj2lightDir, lightPos.normal));
//         // 直接光照核心公式：发射光 * BRDF * 物体点积 * 光源点积 / 距离平方 / 光源PDF
//         l_dir = lightPos.emit * inter.m->eval(ray.direction, obj2lightDir, inter.normal) * dot_obj * dot_light / dist_sq / lightPdf;
//     }

//     // ------------------------ 修复问题3：俄罗斯轮盘赌（正确概率判断+合理阈值） ------------------------
//     // 以概率(1-RussianRoulette)丢弃间接光照，直接返回直接光照
//     if (get_random_float() > RussianRoulette)
//         return l_dir;

//     // ------------------------ 间接光照计算（修复自相交+非负点积） ------------------------
//     // 采样物体表面的出射方向（间接光照的入射方向）
//     Vector3f obj2objDir = inter.m->sample(ray.direction, inter.normal).normalized();
//     // 偏移光线原点，避免自相交
//     Ray obj2objRay(ray_origin, obj2objDir);
//     Intersection objInter = Scene::intersect(obj2objRay);

//     // 命中非发光物体，才计算间接光照
//     if (objInter.happened && !objInter.m->hasEmission())
//     {
//         float pdf = inter.m->pdf(ray.direction, obj2objDir, inter.normal);
//         // 过滤无效PDF（避免除以0）
//         if (pdf < EPSILON)
//             return l_dir;
//         // 修复问题4：非负点积，避免负光照
//         float dot_indir = std::max(0.0f, dotProduct(obj2objDir, inter.normal));
//         // 间接光照核心公式：递归采样颜色 * BRDF * 点积 / 采样PDF / 轮盘赌概率
//         l_indir = castRay(obj2objRay, depth + 1) * inter.m->eval(ray.direction, obj2objDir, inter.normal) * dot_indir / pdf / RussianRoulette;
//     }

//     // 返回直接光照+间接光照总和
//     return l_dir + l_indir;
// }