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

    Vector3f hitPoint = inter.coords;          // 交点坐标
    Vector3f N = inter.normal;                 // normal
    Vector3f l_dir(0, 0, 0), l_indir(0, 0, 0); // 直接光照和间接光照
    // 随机采样光源上一点
    Intersection lightPos;
    float lightPdf = 0.0f;
    sampleLight(lightPos, lightPdf);
    // 物体交点指向光源点的向量
    Vector3f obj2lightDir = (lightPos.coords - hitPoint).normalized();
    // 偏移光线原点，避免自相交
    Vector3f obj2lightRayOrig = (dotProduct(obj2lightDir, N) < 0) ? hitPoint - N * EPSILON : hitPoint + N * EPSILON;
    float dist = (lightPos.coords - obj2lightRayOrig).norm();

    // 判断物体和光源之间是否有遮挡
    Ray obj2lightRay(obj2lightRayOrig, obj2lightDir);
    Intersection check = Scene::intersect(obj2lightRay);
    // 没有遮挡则计算直接光照
    if (check.happened && fabs(dist - check.distance) < EPSILON)
    {
        l_dir = lightPos.emit * inter.m->eval(ray.direction, obj2lightDir, N) * dotProduct(obj2lightDir, N) * dotProduct(-obj2lightDir, lightPos.normal) / (dist * dist) / lightPdf;
    }

    // 俄罗斯轮盘赌判断是否继续
    if (get_random_float() > RussianRoulette)
        return l_dir;
    // 随机采样一个出射方向
    Vector3f obj2objDir = inter.m->sample(ray.direction, N).normalized();
    // 偏移光线原点，避免自相交
    Vector3f obj2objRayOrig = (dotProduct(obj2objDir, N) < 0) ? hitPoint - N * EPSILON : hitPoint + N * EPSILON;
    Ray obj2objRay(obj2objRayOrig, obj2objDir);
    Intersection objInter = Scene::intersect(obj2objRay);
    // 判断是否是不发光物体
    if (objInter.happened && !objInter.m->hasEmission())
    {
        float pdf = inter.m->pdf(ray.direction, obj2objDir, N);
        // 过滤无效PDF（避免除以0）
        if (pdf < EPSILON)
            return l_dir;
        l_indir = castRay(obj2objRay, depth + 1) * inter.m->eval(ray.direction, obj2objDir, N) * dotProduct(obj2objDir, N) / pdf / RussianRoulette;
    }
    return l_dir + l_indir;
}
