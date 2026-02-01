cmake_minimum_required(VERSION 3.10)
project(RayTracing)

set(CMAKE_CXX_STANDARD 17)

# 查找系统线程库（跨平台，Linux/macOS找pthread，Windows找kernel32）
find_package(Threads REQUIRED)

add_executable(RayTracing main.cpp Object.hpp Vector.cpp Vector.hpp Sphere.hpp global.hpp Triangle.hpp Scene.cpp
        Scene.hpp Light.hpp AreaLight.hpp BVH.cpp BVH.hpp Bounds3.hpp Ray.hpp Material.hpp Intersection.hpp
        Renderer.cpp Renderer.hpp)

# 链接线程库（核心！将pthread链接到可执行文件）
target_link_libraries(RayTracing PRIVATE Threads::Threads)