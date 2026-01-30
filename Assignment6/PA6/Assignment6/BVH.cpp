#include <algorithm>
#include <cassert>
#include "BVH.hpp"

BVHAccel::BVHAccel(std::vector<Object *> p, int maxPrimsInNode,
                   SplitMethod splitMethod)
    : maxPrimsInNode(std::min(255, maxPrimsInNode)), splitMethod(splitMethod),
      primitives(std::move(p))
{
    time_t start, stop;
    time(&start);
    if (primitives.empty())
        return;
    if (splitMethod == SplitMethod::NAIVE)
        root = recursiveBuild(primitives); // 递归构建BVH树
    else if (splitMethod == SplitMethod::SAH)
        root = recursiveBuildSAH(primitives);

    time(&stop);
    // 输出构建耗时
    double diff = difftime(stop, start);
    int hrs = (int)diff / 3600;
    int mins = ((int)diff / 60) - (hrs * 60);
    int secs = (int)diff - (hrs * 3600) - (mins * 60);

    printf(
        "\rBVH Generation complete: \nTime Taken: %i hrs, %i mins, %i secs\n\n",
        hrs, mins, secs);
}

BVHBuildNode *BVHAccel::recursiveBuild(std::vector<Object *> objects)
{
    BVHBuildNode *node = new BVHBuildNode(); // 创建当前节点

    // 计算当前节点所有几何体的总包围盒
    // Bounds3 bounds;
    // for (int i = 0; i < objects.size(); ++i)
    //     bounds = Union(bounds, objects[i]->getBounds());

    // 终止条件（叶节点）这里直接取1，实际上应该由maxPrimsInNode决定
    if (objects.size() == 1)
    {
        // Create leaf _BVHBuildNode_
        node->bounds = objects[0]->getBounds();
        node->object = objects[0];
        node->left = nullptr;
        node->right = nullptr;
        return node;
    }
    // 2个几何体：拆分为两个叶节点
    else if (objects.size() == 2)
    {
        node->left = recursiveBuild(std::vector{objects[0]});
        node->right = recursiveBuild(std::vector{objects[1]});

        node->bounds = Union(node->left->bounds, node->right->bounds);
        return node;
    }
    // 递归分割
    else
    {
        // 计算所有几何体中心的包围盒
        Bounds3 centroidBounds;
        for (int i = 0; i < objects.size(); ++i)
            centroidBounds =
                Union(centroidBounds, objects[i]->getBounds().Centroid());
        // 取最长轴（0=x,1=y,2=z）分割
        int dim = centroidBounds.maxExtent();
        // 按最长轴的中心坐标排序几何体
        switch (dim)
        {
        case 0: // x轴排序
            std::sort(objects.begin(), objects.end(), [](auto f1, auto f2)
                      { return f1->getBounds().Centroid().x <
                               f2->getBounds().Centroid().x; });
            break;
        case 1: // y轴排序
            std::sort(objects.begin(), objects.end(), [](auto f1, auto f2)
                      { return f1->getBounds().Centroid().y <
                               f2->getBounds().Centroid().y; });
            break;
        case 2: // z轴排序
            std::sort(objects.begin(), objects.end(), [](auto f1, auto f2)
                      { return f1->getBounds().Centroid().z <
                               f2->getBounds().Centroid().z; });
            break;
        }
        // 按中点分割为左右两组
        auto beginning = objects.begin();
        auto middling = objects.begin() + (objects.size() / 2);
        auto ending = objects.end();

        auto leftshapes = std::vector<Object *>(beginning, middling); // 左半部分
        auto rightshapes = std::vector<Object *>(middling, ending);   // 右半部分

        assert(objects.size() == (leftshapes.size() + rightshapes.size())); // 校验分割正确性

        node->left = recursiveBuild(leftshapes);
        node->right = recursiveBuild(rightshapes);

        node->bounds = Union(node->left->bounds, node->right->bounds);
    }

    return node;
}

BVHBuildNode *BVHAccel::recursiveBuildSAH(std::vector<Object *> objects)
{
    BVHBuildNode *node = new BVHBuildNode();

    // Step 1：计算当前节点的总包围盒
    Bounds3 bounds;
    for (auto obj : objects)
    {
        bounds = Union(bounds, obj->getBounds());
    }

    // Step 2：终止条件（叶节点）
    if (objects.size() <= maxPrimsInNode)
    {
        node->bounds = bounds;
        node->object = (objects.size() == 1) ? objects[0] : nullptr;
        // 若叶节点有多个几何体，可存列表（简化版暂存第一个，实际需扩展）
        return node;
    }

    // Step 3：SAH分割（核心逻辑）
    int dim = bounds.maxExtent();                // 选择最长轴作为分割轴
    int nBuckets = 16;                           // SAH采样桶数（16是效率/精度的平衡）
    std::vector<Bounds3> bucketBounds(nBuckets); // 每个桶的包围盒
    std::vector<int> bucketCount(nBuckets, 0);   // 每个桶的几何体数量

    // Step 3.1：计算分割轴的范围
    Bounds3 centroidBounds;
    for (auto obj : objects)
    {
        centroidBounds = Union(centroidBounds, obj->getBounds().Centroid());
    }
    float minCoord = (dim == 0) ? centroidBounds.pMin.x : (dim == 1) ? centroidBounds.pMin.y
                                                                     : centroidBounds.pMin.z;
    float maxCoord = (dim == 0) ? centroidBounds.pMax.x : (dim == 1) ? centroidBounds.pMax.y
                                                                     : centroidBounds.pMax.z;
    if (maxCoord == minCoord)
    {
        // 所有几何体中心重合，退化为简单分割
        auto mid = objects.begin() + objects.size() / 2;
        auto left = std::vector<Object *>(objects.begin(), mid);
        auto right = std::vector<Object *>(mid, objects.end());
        node->left = recursiveBuild(left);
        node->right = recursiveBuild(right);
        node->bounds = Union(node->left->bounds, node->right->bounds);
        return node;
    }

    // Step 3.2：将几何体分配到桶中
    float invBucketWidth = nBuckets / (maxCoord - minCoord);
    for (auto obj : objects)
    {
        float coord = (dim == 0) ? obj->getBounds().Centroid().x : (dim == 1) ? obj->getBounds().Centroid().y
                                                                              : obj->getBounds().Centroid().z;
        int bucketIdx = std::min(nBuckets - 1, (int)((coord - minCoord) * invBucketWidth));
        bucketBounds[bucketIdx] = Union(bucketBounds[bucketIdx], obj->getBounds());
        bucketCount[bucketIdx]++;
    }

    // Step 3.3：计算每个分割点的SAH代价
    std::vector<float> bucketCost(nBuckets - 1);
    float totalArea = bounds.SurfaceArea();
    const float Ct = 1.0f; // 遍历节点的固定代价
    for (int i = 0; i < nBuckets - 1; i++)
    {
        // 计算左子节点（0~i桶）的表面积和数量
        Bounds3 leftBounds;
        int leftCount = 0;
        for (int j = 0; j <= i; j++)
        {
            leftBounds = Union(leftBounds, bucketBounds[j]);
            leftCount += bucketCount[j];
        }

        // 计算右子节点（i+1~nBuckets-1桶）的表面积和数量
        Bounds3 rightBounds;
        int rightCount = 0;
        for (int j = i + 1; j < nBuckets; j++)
        {
            rightBounds = Union(rightBounds, bucketBounds[j]);
            rightCount += bucketCount[j];
        }

        // 计算SAH代价
        float leftArea = leftBounds.SurfaceArea();
        float rightArea = rightBounds.SurfaceArea();
        bucketCost[i] = Ct + (leftCount * leftArea + rightCount * rightArea) / totalArea;
    }

    // Step 3.4：选择代价最小的分割点
    float minCost = kInfinity;
    int bestBucket = 0;
    for (int i = 0; i < nBuckets - 1; i++)
    {
        if (bucketCost[i] < minCost)
        {
            minCost = bucketCost[i];
            bestBucket = i;
        }
    }

    // Step 3.5：按最优分割点拆分几何体
    float splitCoord = minCoord + (bestBucket + 1) * (maxCoord - minCoord) / nBuckets;
    auto leftIt = std::partition(objects.begin(), objects.end(), [&](Object *obj)
                                 {
            float coord = (dim == 0) ? obj->getBounds().Centroid().x :
                          (dim == 1) ? obj->getBounds().Centroid().y : obj->getBounds().Centroid().z;
            return coord < splitCoord; });

    std::vector<Object *> leftObjects(objects.begin(), leftIt);
    std::vector<Object *> rightObjects(leftIt, objects.end());

    // 容错：避免某一子节点为空
    if (leftObjects.empty() || rightObjects.empty())
    {
        auto mid = objects.begin() + objects.size() / 2;
        leftObjects = std::vector<Object *>(objects.begin(), mid);
        rightObjects = std::vector<Object *>(mid, objects.end());
    }

    // Step 4：递归构建左右子节点
    node->left = recursiveBuild(leftObjects);
    node->right = recursiveBuild(rightObjects);
    node->bounds = Union(node->left->bounds, node->right->bounds);

    return node;
}

Intersection BVHAccel::Intersect(const Ray &ray) const
{
    Intersection isect;
    if (!root)
        return isect;
    isect = BVHAccel::getIntersection(root, ray);
    return isect;
}

Intersection BVHAccel::getIntersection(BVHBuildNode *node, const Ray &ray) const
{
    // TODO Traverse the BVH to find intersection
    Intersection isect;
    std::array<int, 3> dirIsNeg = {ray.direction.x < 0, ray.direction.y < 0, ray.direction.z < 0};
    // 没有交点 直接返回
    if (!node->bounds.IntersectP(ray, ray.direction_inv, dirIsNeg))
        return isect;
    // 叶子结点
    if (node->left == nullptr && node->right == nullptr)
    {
        isect = node->object->getIntersection(ray);
        return isect;
    }
    // 非叶节点
    Intersection hitLeft = getIntersection(node->left, ray);
    Intersection hitRight = getIntersection(node->right, ray);
    // 优先返回距离更近的交点（t值更小），无交点则返回空
    return hitLeft.distance < hitRight.distance ? hitLeft : hitRight;
}