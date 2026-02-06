# 基础配置：CMake最低版本+项目信息（适配3.16，兼容WSL）
cmake_minimum_required(VERSION 3.16 FATAL_ERROR)
project(ropesim VERSION 1.0 LANGUAGES C CXX)

# 强制C++11标准（作业代码必需，兼容range-based for/auto等特性）
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 关键修复：WSL下OpenGL/X11查找（适配CMake3.16，避免组件识别失败）
# 基础查找OpenGL核心库，自动初始化OPENGL_INCLUDE_DIR/OPENGL_LIBRARIES
find_package(OpenGL REQUIRED)
# WSL专属配置：手动补全X11相关库（窗口渲染必需，解决"missing X11"）
if(UNIX AND NOT APPLE)
    # 禁用无关编译警告，适配WSL图形兼容层
    add_compile_options(-Wno-undef -Wno-unused-variable -Wno-sign-compare)
    # 链接所有X11依赖库（WSL OpenGL窗口创建必需）
    set(EXTRA_LIBS X11 GL Xrandr Xinerama Xcursor Xi)
endif()

# 应用程序核心源码（作业指定的3个核心文件）
set(APPLICATION_SOURCE
    rope.cpp
    application.cpp
    main.cpp
)

# 头文件包含目录（优先系统库，再作业库）
include_directories(
    ${OPENGL_INCLUDE_DIR}          # OpenGL核心头文件（必选）
    ${CMAKE_SOURCE_DIR}/CGL/include # CGL库头文件（作业本地路径，无需环境变量）
    ${CMAKE_SOURCE_DIR}/CGL/deps    # CGL依赖库（glfw/glew）头文件
    /usr/include/GL                # GLEW系统头文件
    /usr/include/GLFW              # GLFW系统头文件
    /usr/include/freetype2         # FreeType头文件（CGL文字渲染用）
)

# 库链接目录（指定CGL/系统库的编译库路径）
link_directories(
    ${CMAKE_SOURCE_DIR}/CGL/lib    # CGL库编译路径（作业本地）
    /usr/lib/x86_64-linux-gnu      # 系统图形库路径（GLEW/GLFW/OpenGL）
)

# 生成可执行文件（命名ropesim，关联源码）
add_executable(ropesim ${APPLICATION_SOURCE})

# 可执行文件输出路径（build/bin，规范且无权限问题）
set(EXECUTABLE_OUTPUT_PATH ${CMAKE_BINARY_DIR}/bin)

# 核心库链接（按「作业库→系统库→依赖库」顺序，WSL链接器敏感）
target_link_libraries(ropesim
    # 作业本地库（CGL核心库，优先链接）
    CGL
    # 系统图形库（必选，按依赖顺序排列）
    glew
    glfw
    ${OPENGL_LIBRARIES}
    # WSL专属库（窗口渲染必需）
    ${EXTRA_LIBS}
    # 其他依赖库（CGL/图形库必需）
    freetype
    ${CMAKE_THREADS_INIT}
    m # 数学库（Linux下C++必需）
)

# 苹果系统专属配置（WSL下无影响，保留以兼容跨平台）
if(APPLE)
    set_property(TARGET ropesim APPEND_STRING PROPERTY COMPILE_FLAGS
        "-Wno-deprecated-declarations -Wno-c++11-extensions")
endif(APPLE)

# 编译优化：开启O2优化，关闭多余警告（作业调试/运行兼顾）
target_compile_options(ropesim PRIVATE
    -O2
    -Wall
    -Wno-deprecated-declarations
)