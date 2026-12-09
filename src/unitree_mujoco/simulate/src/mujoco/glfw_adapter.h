/**
 * @file glfw_adapter.h
 * @brief Glfw adapter interfaces, state and value helpers.
 */
// Copyright 2023 DeepMind Technologies Limited
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef MUJOCO_SIMULATE_GLFW_ADAPTER_H_
#define MUJOCO_SIMULATE_GLFW_ADAPTER_H_

#include <utility>

#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>
#include "platform_ui_adapter.h"

#ifdef __APPLE__
#include <optional>
#include "glfw_corevideo.h"
#endif

namespace mujoco
{
  /**
   * @brief Glfw adapter state and value representation used by this component.
   */
  class GlfwAdapter : public PlatformUIAdapter
  {
  public:
    /**
     * @brief Construct GlfwAdapter from the supplied dependencies and initial configuration.
     */
    GlfwAdapter();
    /**
     * @brief Release the resources owned by this GlfwAdapter instance.
     */
    ~GlfwAdapter() override;

    /**
     * @brief Read the current cursor position.
     * @return The `std::pair<double, double>` result computed from the accepted input values.
     */
    std::pair<double, double> GetCursorPosition() const override;
    /**
     * @brief Read the current display pixels per inch.
     * @return The result of `25.4 * vidmode_.width / width_mm`.
     */
    double GetDisplayPixelsPerInch() const override;
    /**
     * @brief Read the current framebuffer size.
     * @return The `std::pair<int, int>` result computed from the accepted input values.
     */
    std::pair<int, int> GetFramebufferSize() const override;
    /**
     * @brief Read the current window size.
     * @return The `std::pair<int, int>` result computed from the accepted input values.
     */
    std::pair<int, int> GetWindowSize() const override;
    /**
     * @brief Read is gpu accelerated from the current stored state.
     * @return The constant `true` required by this implementation.
     */
    bool IsGPUAccelerated() const override;
    /**
     * @brief Poll events.
     */
    void PollEvents() override;
    /**
     * @brief Replace the configured clipboard string.
     * @param[in] text Text text used by this operation.
     */
    void SetClipboardString(const char *text) override;
    /**
     * @brief Replace the configured v sync.
     * @param[in] enabled Whether the caller requests the feature or output path to be enabled.
     */
    void SetVSync(bool enabled) override;
    /**
     * @brief Replace the configured window title.
     * @param[in] title Title text used by this operation.
     */
    void SetWindowTitle(const char *title) override;
    /**
     * @brief Read whether the platform window has a pending close request.
     * @return The result of `Glfw().glfwWindowShouldClose(window_)`.
     */
    bool ShouldCloseWindow() const override;
    /**
     * @brief Present the current OpenGL frame through the adapter-owned window.
     */
    void SwapBuffers() override;
    /**
     * @brief Switch the retained window between its saved windowed bounds and fullscreen monitor
     *   mode.
     */
    void ToggleFullscreen() override;

    /**
     * @brief Read is left mouse button pressed from the current stored state.
     * @return The result of `Glfw().glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_LEFT) ==
     *   GLFW_PRESS`.
     */
    bool IsLeftMouseButtonPressed() const override;
    /**
     * @brief Read is middle mouse button pressed from the current stored state.
     * @return The result of `Glfw().glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_MIDDLE) ==
     *   GLFW_PRESS`.
     */
    bool IsMiddleMouseButtonPressed() const override;
    /**
     * @brief Read is right mouse button pressed from the current stored state.
     * @return The result of `Glfw().glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_RIGHT) ==
     *   GLFW_PRESS`.
     */
    bool IsRightMouseButtonPressed() const override;

    /**
     * @brief Read is alt key pressed from the current stored state.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool IsAltKeyPressed() const override;
    /**
     * @brief Read is left alt key pressed from the current stored state.
     * @return The result of `Glfw().glfwGetKey(window_, GLFW_KEY_LEFT_ALT) == GLFW_PRESS`.
     */
    bool IsLeftAltKeyPressed() const override;
    /**
     * @brief Check whether right alt key code holds for the supplied state.
     * @param[in] key Key value checked against `GLFW_KEY_RIGHT_ALT`.
     * @return The result of `key == GLFW_KEY_RIGHT_ALT`.
     */
    bool IsRightAltKeyCode(int key) const override;
    /**
     * @brief Read is ctrl key pressed from the current stored state.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool IsCtrlKeyPressed() const override;
    /**
     * @brief Read is shift key pressed from the current stored state.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    bool IsShiftKeyPressed() const override;

    /**
     * @brief Check whether mouse button down event holds for the supplied state.
     * @param[in] act Act value checked against `GLFW_PRESS`.
     * @return The result of `act == GLFW_PRESS`.
     */
    bool IsMouseButtonDownEvent(int act) const override;
    /**
     * @brief Check whether key down event holds for the supplied state.
     * @param[in] act Act value checked against `GLFW_PRESS`.
     * @return The result of `act == GLFW_PRESS`.
     */
    bool IsKeyDownEvent(int act) const override;

    /**
     * @brief Convert the platform key code into the MuJoCo UI key representation.
     * @param[in] key Key value in the representation given by `int key`.
     * @return Current `key` value.
     */
    int TranslateKeyCode(int key) const override;
    /**
     * @brief Convert the platform mouse button to the MuJoCo UI button representation.
     * @param[in] button Button value checked against `GLFW_MOUSE_BUTTON_LEFT`,
     *   `GLFW_MOUSE_BUTTON_RIGHT`, `GLFW_MOUSE_BUTTON_MIDDLE`.
     * @return The `mjtButton` result computed from the accepted input values.
     */
    mjtButton TranslateMouseButton(int button) const override;

  private:
    GLFWvidmode vidmode_;
    GLFWwindow *window_;

    // store last window information when going to full screen
    std::pair<int, int> window_pos_;
    std::pair<int, int> window_size_;

#ifdef __APPLE__
    // Workaround for perpertually broken OpenGL VSync on macOS,
    // most recently https://github.com/glfw/glfw/issues/2249.
    std::optional<GlfwCoreVideo> core_video_;
#endif
  };
} // namespace mujoco

#endif // MUJOCO_SIMULATE_GLFW_ADAPTER_H_
