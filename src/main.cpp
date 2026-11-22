// Vehicle Dynamics Simulator: a six-degree-of-freedom car you can drive.
//
// Keys: W/Up throttle, S/Down brake, A/Left and D/Right steer, R reset, Esc setup menu,
// 1-6 cameras (C cycles), M track map. In the orbit camera, drag with the left mouse button and use the wheel.

#include <glad/glad.h>

#include <GLFW/glfw3.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "driving/DriverControls.h"
#include "game/Game.h"
#include "imgui.h"
#include "backends/imgui_impl_glfw.h"
#include "backends/imgui_impl_opengl3.h"
#include "ui/Hud.h"
#include "ui/PauseMenu.h"
#include "ui/Scene3D.h"
#include <cmath>

namespace
{

    void glfwErrorCallback(int code, const char *description)
    {
        std::fprintf(stderr, "GLFW error %d: %s\n", code, description);
    }

    // Reads the driving keys. Arrow keys work as well as WASD.
    driving::KeyState readDrivingKeys()
    {
        driving::KeyState keys;
        keys.throttle = ImGui::IsKeyDown(ImGuiKey_W) || ImGui::IsKeyDown(ImGuiKey_UpArrow);
        keys.brake = ImGui::IsKeyDown(ImGuiKey_S) || ImGui::IsKeyDown(ImGuiKey_DownArrow);
        keys.steerLeft = ImGui::IsKeyDown(ImGuiKey_A) || ImGui::IsKeyDown(ImGuiKey_LeftArrow);
        keys.steerRight = ImGui::IsKeyDown(ImGuiKey_D) || ImGui::IsKeyDown(ImGuiKey_RightArrow);
        return keys;
    }

} // namespace

int main(int argc, char **argv)
{
    // --frames N: exit after N frames. Used by automated tests. 0 means run until the window closes.
    long maxFrames = 0;
    for (int i = 1; i + 1 < argc; ++i)
    {
        if (std::strcmp(argv[i], "--frames") == 0)
        {
            maxFrames = std::atol(argv[i + 1]);
        }
    }

    glfwSetErrorCallback(glfwErrorCallback);
    if (!glfwInit())
    {
        std::fprintf(stderr, "Failed to initialise GLFW\n");
        return 1;
    }

    const char *glslVersion = "#version 330";
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
#ifdef __APPLE__
    glslVersion = "#version 150";
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);
#endif

    GLFWwindow *window = glfwCreateWindow(1600, 900, "Vehicle Dynamics Simulator: chassis, six degrees of freedom", nullptr, nullptr);
    if (!window)
    {
        std::fprintf(stderr, "Failed to create the window (an OpenGL 3.3 display is needed)\n");
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    if (!gladLoadGLLoader(reinterpret_cast<GLADloadproc>(glfwGetProcAddress)))
    {
        std::fprintf(stderr, "Failed to load OpenGL functions\n");
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO &io = ImGui::GetIO();
    // The arrow keys drive the car, so they must not also move the interface focus.
    io.ConfigFlags &= ~ImGuiConfigFlags_NavEnableKeyboard;
    io.IniFilename = nullptr; // no layout file: the window has a fixed layout
    ImGui::StyleColorsDark();
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init(glslVersion);

    // The car is a 1993 Mazda MX-5 (NA) 1.6 litre; see README for the sources of each value.
    game::Game game(vehicle::mazdaMx5Na1993(), game::Course::Full);
    ui::CameraMode camera = ui::CameraMode::Chase;
    ui::OrbitView orbit;
    bool showMap = false;

    double lastTime = glfwGetTime();
    long frame = 0;

    while (!glfwWindowShouldClose(window))
    {
        glfwPollEvents();

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        const double now = glfwGetTime();
        const double elapsed = now - lastTime;
        lastTime = now;

        if (ImGui::IsKeyPressed(ImGuiKey_Escape))
        {
            game.setPaused(!game.paused());
        }
        if (ImGui::IsKeyPressed(ImGuiKey_R))
        {
            game.reset();
        }
        if (ImGui::IsKeyPressed(ImGuiKey_M))
        {
            showMap = !showMap;
        }
        if (ImGui::IsKeyPressed(ImGuiKey_C))
        {
            const int next = (static_cast<int>(camera) + 1) % ui::kCameraModeCount;
            camera = static_cast<ui::CameraMode>(next);
        }
        const ImGuiKey cameraKeys[ui::kCameraModeCount] = {ImGuiKey_1, ImGuiKey_2, ImGuiKey_3, ImGuiKey_4, ImGuiKey_5, ImGuiKey_6};
        for (int i = 0; i < ui::kCameraModeCount; ++i)
        {
            if (ImGui::IsKeyPressed(cameraKeys[i]))
            {
                camera = static_cast<ui::CameraMode>(i);
            }
        }
        // Orbit camera: drag to turn it around the car, and use the wheel to move closer or further.
        if (camera == ui::CameraMode::Orbit && !game.paused())
        {
            if (ImGui::IsMouseDown(ImGuiMouseButton_Left))
            {
                orbit.azimuth -= io.MouseDelta.x * 0.01;
                orbit.elevation += io.MouseDelta.y * 0.01;
                orbit.elevation = std::clamp(orbit.elevation, -0.2, 1.4);
            }
            orbit.distance *= std::exp(-0.1 * io.MouseWheel);
            orbit.distance = std::clamp(orbit.distance, 3.0, 60.0);
        }

        game.update(elapsed, readDrivingKeys());

        const ImVec2 size = io.DisplaySize;
        ui::drawWorld(ImGui::GetBackgroundDrawList(), ImVec2(0.0f, 0.0f), size, game.model(), camera, orbit);

        bool quit = false;
        if (game.paused())
        {
            ImGui::GetForegroundDrawList()->AddRectFilled(ImVec2(0.0f, 0.0f), size, IM_COL32(0, 0, 0, 110));
            quit = ui::drawPauseMenu(game);
        }
        else
        {
            ui::drawHud(ImGui::GetForegroundDrawList(), size, game, camera, showMap);
        }
        if (quit)
        {
            glfwSetWindowShouldClose(window, GLFW_TRUE);
        }

        ImGui::Render();
        int fbWidth = 0;
        int fbHeight = 0;
        glfwGetFramebufferSize(window, &fbWidth, &fbHeight);
        glViewport(0, 0, fbWidth, fbHeight);
        glClearColor(0.1f, 0.12f, 0.16f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(window);

        ++frame;
        if (maxFrames > 0 && frame >= maxFrames)
        {
            break;
        }
    }

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
