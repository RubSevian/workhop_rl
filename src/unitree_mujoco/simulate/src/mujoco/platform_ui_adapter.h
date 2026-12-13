/**
 * @file platform_ui_adapter.h
 * @brief Platform ui adapter interfaces, state and value helpers.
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

#ifndef MUJOCO_SIMULATE_PLATFORM_UI_ADAPTER_H_
#define MUJOCO_SIMULATE_PLATFORM_UI_ADAPTER_H_

#include <utility>
#include <iostream>
#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

namespace mujoco
{
  /**
   * @brief Platform ui adapter state and value representation used by this component.
   */
  class PlatformUIAdapter
  {
  public:
    virtual ~PlatformUIAdapter() = default;

    /**
     * @brief Read state from the current stored state.
     * @return Current `state_` value.
     */
    inline mjuiState &state() { return state_; }
    /**
     * @brief Read state from the current stored state.
     * @return Current `state_` value.
     */
    inline const mjuiState &state() const { return state_; }

    /**
     * @brief Read mjr context from the current stored state.
     * @return Current `con_` value.
     */
    inline mjrContext &mjr_context() { return con_; }
    /**
     * @brief Read mjr context from the current stored state.
     * @return Current `con_` value.
     */
    inline const mjrContext &mjr_context() const { return con_; }

    /**
     * @brief Store the callback dispatched when retained platform UI events are updated.
     * @param event_callback Event callback value in the representation given by `void
     *   (*event_callback)(mjuiState *)`.
     */
    inline void SetEventCallback(void (*event_callback)(mjuiState *))
    {
      event_callback_ = event_callback;
    }

    /**
     * @brief Store the callback dispatched when window/UI layout must be recalculated.
     * @param layout_callback Layout callback value in the representation given by `void
     *   (*layout_callback)(mjuiState *)`.
     */
    inline void SetLayoutCallback(void (*layout_callback)(mjuiState *))
    {
      layout_callback_ = layout_callback;
    }

    // Optionally overridable function to (re)create an mjrContext for an mjModel
    /**
     * @brief Optionally overridable function to (re)create an mjrContext for an mjModel.
     * @param[in] m M value in the representation given by `const mjModel *m`.
     * @param[in] fontscale Fontscale value in the representation given by `int fontscale`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    virtual bool RefreshMjrContext(const mjModel *m, int fontscale);

    /**
     * @brief Recreate or resize the MuJoCo render context to satisfy the requested framebuffer
     *   dimensions.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    virtual bool EnsureContextSize();

    // Pure virtual functions to be implemented by individual adapters
    /**
     * @brief Pure virtual functions to be implemented by individual adapters.
     * @return The `std::pair<double, double>` result computed from the accepted input values.
     */
    virtual std::pair<double, double> GetCursorPosition() const = 0;
    /**
     * @brief Read the current display pixels per inch.
     * @return The `double` result computed from the accepted input values.
     */
    virtual double GetDisplayPixelsPerInch() const = 0;
    /**
     * @brief Read the current framebuffer size.
     * @return The `std::pair<int, int>` result computed from the accepted input values.
     */
    virtual std::pair<int, int> GetFramebufferSize() const = 0;
    /**
     * @brief Read the current window size.
     * @return The `std::pair<int, int>` result computed from the accepted input values.
     */
    virtual std::pair<int, int> GetWindowSize() const = 0;
    /**
     * @brief Check whether gpu accelerated holds for the supplied state.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    virtual bool IsGPUAccelerated() const = 0;
    /**
     * @brief Poll events.
     */
    virtual void PollEvents() = 0;
    /**
     * @brief Replace the configured clipboard string.
     * @param[in] text Text text used by this operation.
     */
    virtual void SetClipboardString(const char *text) = 0;
    /**
     * @brief Replace the configured v sync.
     * @param[in] enabled Whether the caller requests the feature or output path to be enabled.
     */
    virtual void SetVSync(bool enabled) = 0;
    /**
     * @brief Replace the configured window title.
     * @param[in] title Title text used by this operation.
     */
    virtual void SetWindowTitle(const char *title) = 0;
    /**
     * @brief Read whether the platform window has a pending close request.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    virtual bool ShouldCloseWindow() const = 0;
    /**
     * @brief Present the current OpenGL frame through the adapter-owned window.
     */
    virtual void SwapBuffers() = 0;
    /**
     * @brief Switch the retained window between its saved windowed bounds and fullscreen monitor
     *   mode.
     */
    virtual void ToggleFullscreen() = 0;

    /**
     * @brief Check whether left mouse button pressed holds for the supplied state.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    virtual bool IsLeftMouseButtonPressed() const = 0;
    /**
     * @brief Check whether middle mouse button pressed holds for the supplied state.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    virtual bool IsMiddleMouseButtonPressed() const = 0;
    /**
     * @brief Check whether right mouse button pressed holds for the supplied state.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    virtual bool IsRightMouseButtonPressed() const = 0;

    /**
     * @brief Check whether alt key pressed holds for the supplied state.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    virtual bool IsAltKeyPressed() const = 0;
    /**
     * @brief Check whether left alt key pressed holds for the supplied state.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    virtual bool IsLeftAltKeyPressed() const = 0;
    /**
     * @brief Check whether right alt key code holds for the supplied state.
     * @param[in] key Key value in the representation given by `int key`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    virtual bool IsRightAltKeyCode(int key) const = 0;
    /**
     * @brief Check whether ctrl key pressed holds for the supplied state.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    virtual bool IsCtrlKeyPressed() const = 0;
    /**
     * @brief Check whether shift key pressed holds for the supplied state.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    virtual bool IsShiftKeyPressed() const = 0;

    /**
     * @brief Check whether mouse button down event holds for the supplied state.
     * @param[in] act Act value in the representation given by `int act`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    virtual bool IsMouseButtonDownEvent(int act) const = 0;
    /**
     * @brief Check whether key down event holds for the supplied state.
     * @param[in] act Act value in the representation given by `int act`.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    virtual bool IsKeyDownEvent(int act) const = 0;

    /**
     * @brief Convert the platform key code into the MuJoCo UI key representation.
     * @param[in] key Key value in the representation given by `int key`.
     * @return The `int` result computed from the accepted input values.
     */
    virtual int TranslateKeyCode(int key) const = 0;
    /**
     * @brief Convert the platform mouse button to the MuJoCo UI button representation.
     * @param[in] button Button value in the representation given by `int button`.
     * @return The `mjtButton` result computed from the accepted input values.
     */
    virtual mjtButton TranslateMouseButton(int button) const = 0;

    bool key_7_pressed_ = false;
    bool key_8_pressed_ = false;
    bool key_9_pressed_ = false;

  protected:
    /**
     * @brief Construct PlatformUIAdapter from the supplied dependencies and initial configuration.
     */
    PlatformUIAdapter();
    /**
     * @brief Release GPU resources held by the adapter render context.
     */
    void FreeMjrContext();

    // Event handlers
    /**
     * @brief Pass dropped file paths to the retained UI event state and registered callback.
     *
     * @details Event handlers
     * @param[in] count Count value in the representation given by `int count`.
     * @param[in] paths Paths text used by this operation.
     */
    void OnFilesDrop(int count, const char **paths);
    /**
     * @brief Update retained key/modifier UI state and dispatch the registered event callback.
     * @param[in] key Key value in the representation given by `int key`.
     * @param[in] scancode Scancode value in the representation given by `int scancode`.
     * @param[in] act Act value in the representation given by `int act`.
     */
    virtual void OnKey(int key, int scancode, int act);
    /**
     * @brief Update retained pointer-button UI state and dispatch the registered event callback.
     * @param[in] button Button value in the representation given by `int button`.
     * @param[in] act Act value in the representation given by `int act`.
     */
    void OnMouseButton(int button, int act);
    /**
     * @brief Update retained pointer coordinates and dispatch the registered UI motion event.
     * @param[in] x X value in the representation given by `double x`.
     * @param[in] y Y value in the representation given by `double y`.
     */
    void OnMouseMove(double x, double y);
    /**
     * @brief Update retained scroll UI state and dispatch the registered event callback.
     * @param[in] xoffset Xoffset value in the representation given by `double xoffset`.
     * @param[in] yoffset Yoffset value in the representation given by `double yoffset`.
     */
    void OnScroll(double xoffset, double yoffset);
    /**
     * @brief Dispatch the registered UI refresh callback for the window.
     */
    void OnWindowRefresh();
    /**
     * @brief Refresh retained window dimensions and request the registered UI layout update.
     * @param[in] width Control-pad or image width in pixels for this coordinate conversion.
     * @param[in] height Control-pad or image height in pixels for this coordinate conversion.
     */
    void OnWindowResize(int width, int height);

    mjuiState state_;
    int last_key_;
    void (*event_callback_)(mjuiState *);
    void (*layout_callback_)(mjuiState *);

    mjrContext con_;
    const mjModel *last_model_ = nullptr;
    int last_fontscale_ = -1;

  private:
    /**
     * @brief Update mjui state.
     */
    void UpdateMjuiState();
  };
} // namespace mujoco

#endif // MUJOCO_SIMULATE_PLATFORM_UI_ADAPTER_H_
