#pragma once

// A 3D window on a MuJoCo simulation, through SDL2 and OpenGL: the camera follows a body, the
// mouse turns it (left drag) and zooms (wheel), and a line of text sits in the corner.

#include <SDL.h>
#include <mujoco/mujoco.h>

#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

class View3d {
public:
    static constexpr int kWidth = 1280;
    static constexpr int kHeight = 720;

    View3d(const mjModel* model, int follow_body) : model_(model) {
        if (SDL_Init(SDL_INIT_VIDEO) != 0) {
            throw std::runtime_error(std::string("SDL: ") + SDL_GetError());
        }
        // MuJoCo draws with the compatibility profile of OpenGL.
        SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_COMPATIBILITY);
        SDL_GL_SetAttribute(SDL_GL_MULTISAMPLESAMPLES, 4);
        SDL_GL_SetAttribute(SDL_GL_MULTISAMPLEBUFFERS, 1);
        window_ = SDL_CreateWindow("ihrs rover on hills", SDL_WINDOWPOS_CENTERED,
                                   SDL_WINDOWPOS_CENTERED, kWidth, kHeight, SDL_WINDOW_OPENGL);
        if (window_ != nullptr) {
            gl_ = SDL_GL_CreateContext(window_);
        }
        if (gl_ == nullptr) {
            const std::string error = SDL_GetError();
            close();
            throw std::runtime_error("SDL: " + error);
        }
        SDL_GL_SetSwapInterval(0); // the simulation sets the pace, not the screen

        mjv_defaultCamera(&camera_);
        camera_.type = mjCAMERA_TRACKING;
        camera_.trackbodyid = follow_body;
        camera_.distance = 5;
        camera_.elevation = -20;
        camera_.azimuth = 20; // looking along +x, from behind the start
        mjv_defaultOption(&option_);
        mjv_defaultScene(&scene_);
        mjr_defaultContext(&context_);
        mjv_makeScene(model_, &scene_, 2000);
        mjr_makeContext(model_, &context_, mjFONTSCALE_150);
    }

    ~View3d() {
        mjv_freeScene(&scene_);
        mjr_freeContext(&context_);
        close();
    }
    View3d(const View3d&) = delete;
    View3d& operator=(const View3d&) = delete;

    /// Handles input and draws one frame; false once the window was closed.
    bool frame(mjData* data, const std::string& text) {
        SDL_Event event;
        while (SDL_PollEvent(&event) != 0) {
            if (event.type == SDL_QUIT) {
                return false;
            }
            if (event.type == SDL_MOUSEMOTION && (event.motion.state & SDL_BUTTON_LMASK) != 0) {
                mjv_moveCamera(model_, mjMOUSE_ROTATE_H, event.motion.xrel / double{kHeight},
                               event.motion.yrel / double{kHeight}, &camera_);
            }
            if (event.type == SDL_MOUSEWHEEL) {
                mjv_moveCamera(model_, mjMOUSE_ZOOM, 0, -0.05 * event.wheel.y, &camera_);
            }
        }
        const mjrRect viewport{0, 0, kWidth, kHeight};
        mjv_updateScene(model_, data, &option_, nullptr, &camera_, mjCAT_ALL, &scene_);
        mjr_render(viewport, &scene_, &context_);
        mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, text.c_str(), nullptr, &context_);
        SDL_GL_SwapWindow(window_);
        return true;
    }

    /// Saves what the window shows as a BMP picture.
    void save(const std::string& path) {
        std::vector<unsigned char> rgb(static_cast<std::size_t>(3 * kWidth * kHeight));
        mjr_readPixels(rgb.data(), nullptr, {0, 0, kWidth, kHeight}, &context_);
        SDL_Surface* picture =
            SDL_CreateRGBSurfaceWithFormat(0, kWidth, kHeight, 24, SDL_PIXELFORMAT_RGB24);
        if (picture == nullptr) {
            return;
        }
        for (int y = 0; y < kHeight; ++y) { // OpenGL rows start at the bottom
            std::memcpy(static_cast<unsigned char*>(picture->pixels) + y * picture->pitch,
                        rgb.data() + static_cast<std::size_t>(3 * kWidth * (kHeight - 1 - y)),
                        static_cast<std::size_t>(3 * kWidth));
        }
        SDL_SaveBMP(picture, path.c_str());
        SDL_FreeSurface(picture);
    }

private:
    void close() {
        if (gl_ != nullptr) {
            SDL_GL_DeleteContext(gl_);
            gl_ = nullptr;
        }
        if (window_ != nullptr) {
            SDL_DestroyWindow(window_);
            window_ = nullptr;
        }
        SDL_Quit();
    }

    const mjModel* model_;
    SDL_Window* window_ = nullptr;
    SDL_GLContext gl_ = nullptr;
    mjvCamera camera_{};
    mjvOption option_{};
    mjvScene scene_{};
    mjrContext context_{};
};
