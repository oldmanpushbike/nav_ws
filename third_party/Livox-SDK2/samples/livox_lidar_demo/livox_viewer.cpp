// Livox Mid360S 实时 3D 点云可视化（OpenGL + SDL2）
// 不依赖 ROS2，不依赖 RViz
//
// 编译: 见 CMakeLists.txt
// 运行: ./livox_viewer /tmp/mid360s_test.json
//
// 操作:
//   - 鼠标拖动：旋转视角
//   - 滚轮：缩放
//   - 按 'R'：重置视角
//   - 按 'C'：清空点云
//   - 按 'P'：暂停/继续

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <mutex>
#include <thread>
#include <vector>

#include <GL/gl.h>
#include <GL/glu.h>
#include <GL/glut.h>
#include <SDL2/SDL.h>

#include "livox_lidar_api.h"

using namespace std::chrono;

// ============ 全局变量 ============
struct PointCloud {
    std::mutex mtx;
    std::vector<float> points;  // x,y,z,intensity 循环
    std::atomic<uint64_t> total{0};
    std::atomic<uint32_t> frames{0};
};
PointCloud g_pc;

std::atomic<bool> g_running{true};
std::atomic<bool> g_paused{false};

// 相机视角
struct Camera {
    float rot_x = 25.0f, rot_y = -45.0f;
    float dist = 5.0f;
    float target[3] = {0, 0, 0};
};
Camera g_cam;

// ============ 点云回调 ============
constexpr size_t kMaxPoints = 30000;  // 限制最多 30000 个点
void PointCloudCb(uint32_t, const uint8_t, LivoxLidarEthernetPacket* data, void*) {
    if (!data || data->data_type != kLivoxLidarCartesianCoordinateHighData) return;
    auto* pts = reinterpret_cast<LivoxLidarCartesianHighRawPoint*>(data->data);
    uint32_t n = data->dot_num;
    if (n == 0) return;

    std::lock_guard<std::mutex> lock(g_pc.mtx);

    // 限制最大点数：超了从头删除
    size_t current_pts = g_pc.points.size() / 4;
    if (current_pts > kMaxPoints) {
        size_t to_remove = (current_pts - kMaxPoints + n) * 4;
        if (to_remove >= g_pc.points.size()) {
            g_pc.points.clear();
        } else {
            g_pc.points.erase(g_pc.points.begin(),
                              g_pc.points.begin() + to_remove);
        }
    }

    g_pc.points.reserve(g_pc.points.size() + n * 4);
    for (uint32_t i = 0; i < n; i++) {
        // 跳过 tag != 0 的无效点
        if (pts[i].tag != 0) continue;
        // 单位: mm -> m
        g_pc.points.push_back(pts[i].x / 1000.0f);
        g_pc.points.push_back(pts[i].y / 1000.0f);
        g_pc.points.push_back(pts[i].z / 1000.0f);
        g_pc.points.push_back(pts[i].reflectivity / 255.0f);  // 反射率归一化
    }
    g_pc.total += n;
    g_pc.frames++;
}

// ============ OpenGL 渲染 ============
void DrawPointCloud() {
    std::vector<float> pts_copy;
    {
        std::lock_guard<std::mutex> lock(g_pc.mtx);
        pts_copy = g_pc.points;
    }
    if (pts_copy.empty()) return;

    glPointSize(2.0f);
    glBegin(GL_POINTS);
    for (size_t i = 0; i + 3 < pts_copy.size(); i += 4) {
        // 用反射率着色（蓝→红）
        float refl = pts_copy[i + 3];
        glColor3f(refl, 0.3f, 1.0f - refl);
        glVertex3f(pts_copy[i], pts_copy[i + 1], pts_copy[i + 2]);
    }
    glEnd();
}

void DrawAxis() {
    glLineWidth(2.0f);
    glBegin(GL_LINES);
    glColor3f(1, 0, 0); glVertex3f(0, 0, 0); glVertex3f(1, 0, 0);  // X 红
    glColor3f(0, 1, 0); glVertex3f(0, 0, 0); glVertex3f(0, 1, 0);  // Y 绿
    glColor3f(0, 0, 1); glVertex3f(0, 0, 0); glVertex3f(0, 0, 1);  // Z 蓝
    glEnd();
}

void DrawHUD() {
    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    gluOrtho2D(0, 1280, 0, 720);
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();

    glColor3f(1, 1, 1);
    char buf[256];
    snprintf(buf, sizeof(buf),
             "Livox Mid360S Viewer | Points: %lu | Frames: %u | %s",
             g_pc.total.load(), g_pc.frames.load(),
             g_paused.load() ? "PAUSED" : "RUNNING");
    glRasterPos2i(20, 700);
    for (const char* p = buf; *p; p++) glutBitmapCharacter(GLUT_BITMAP_HELVETICA_18, *p);

    snprintf(buf, sizeof(buf), "Drag to rotate | Wheel to zoom | R=reset C=clear P=pause");
    glRasterPos2i(20, 680);
    for (const char* p = buf; *p; p++) glutBitmapCharacter(GLUT_BITMAP_HELVETICA_12, *p);

    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
}

void RenderScene() {
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glLoadIdentity();

    // 相机
    gluLookAt(g_cam.dist * std::cos(g_cam.rot_y * M_PI / 180) * std::cos(g_cam.rot_x * M_PI / 180),
              g_cam.dist * std::sin(g_cam.rot_y * M_PI / 180) * std::cos(g_cam.rot_x * M_PI / 180),
              g_cam.dist * std::sin(g_cam.rot_x * M_PI / 180),
              g_cam.target[0], g_cam.target[1], g_cam.target[2],
              0, 0, 1);

    DrawAxis();
    DrawPointCloud();
    DrawHUD();
    SDL_GL_SwapWindow(SDL_GetWindowFromID(0));
}

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "用法: " << argv[0] << " <config.json>\n";
        return 1;
    }

    // 初始化 SDL
    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_TIMER) < 0) {
        std::cerr << "SDL 初始化失败: " << SDL_GetError() << std::endl;
        return 1;
    }

    // 初始化 GLUT（用于字体渲染）
    int glut_argc = 0;
    char* glut_argv[] = {(char*)"viewer"};
    glutInit(&glut_argc, glut_argv);

    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
    SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
    SDL_Window* win = SDL_CreateWindow("Livox Mid360S Viewer",
                                       SDL_WINDOWPOS_CENTERED,
                                       SDL_WINDOWPOS_CENTERED,
                                       1280, 720,
                                       SDL_WINDOW_OPENGL | SDL_WINDOW_SHOWN);
    SDL_GLContext ctx = SDL_GL_CreateContext(win);
    SDL_GL_SetSwapInterval(1);

    // OpenGL 初始化
    glClearColor(0.05f, 0.05f, 0.1f, 1.0f);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_POINT_SMOOTH);
    glHint(GL_POINT_SMOOTH_HINT, GL_NICEST);

    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    gluPerspective(60.0, 1280.0/720.0, 0.05, 100.0);
    glMatrixMode(GL_MODELVIEW);

    // 初始化 Livox SDK
    if (!LivoxLidarSdkInit(argv[1])) {
        std::cerr << "Livox SDK 初始化失败\n";
        return 1;
    }
    SetLivoxLidarPointCloudCallBack(PointCloudCb, nullptr);

    std::cout << "✓ Viewer 已启动 (1280x720)\n"
              << "  操作: 拖动旋转, 滚轮缩放, R重置, C清空, P暂停\n";

    // 主循环
    SDL_Event e;
    int mx0 = -1, my0 = -1;
    while (g_running) {
        while (SDL_PollEvent(&e)) {
            if (e.type == SDL_QUIT) g_running = false;
            if (e.type == SDL_KEYDOWN) {
                if (e.key.keysym.sym == SDLK_ESCAPE) g_running = false;
                if (e.key.keysym.sym == SDLK_r) {
                    g_cam = Camera();
                }
                if (e.key.keysym.sym == SDLK_c) {
                    std::lock_guard<std::mutex> lock(g_pc.mtx);
                    g_pc.points.clear();
                }
                if (e.key.keysym.sym == SDLK_p) {
                    g_paused = !g_paused;
                }
            }
            if (e.type == SDL_MOUSEBUTTONDOWN && e.button.button == SDL_BUTTON_LEFT) {
                mx0 = e.button.x; my0 = e.button.y;
            }
            if (e.type == SDL_MOUSEMOTION && (e.motion.state & SDL_BUTTON_LMASK)) {
                if (mx0 >= 0) {
                    g_cam.rot_y += (e.motion.x - mx0) * 0.5f;
                    g_cam.rot_x += (e.motion.y - my0) * 0.5f;
                    g_cam.rot_x = std::max(-89.0f, std::min(89.0f, g_cam.rot_x));
                }
                mx0 = e.motion.x; my0 = e.motion.y;
            }
            if (e.type == SDL_MOUSEWHEEL) {
                g_cam.dist *= (e.wheel.y > 0 ? 0.9f : 1.1f);
                g_cam.dist = std::max(0.5f, std::min(50.0f, g_cam.dist));
            }
        }

        if (!g_paused) RenderScene();
        else SDL_Delay(50);

        SDL_Delay(16);  // ~60fps
    }

    LivoxLidarSdkUninit();
    SDL_GL_DeleteContext(ctx);
    SDL_DestroyWindow(win);
    SDL_Quit();
    return 0;
}