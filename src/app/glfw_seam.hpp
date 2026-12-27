#pragma once

#include <GLFW/glfw3.h>
#include <unordered_map>

namespace gs::app {

// Poll seam for held GLFW keys/buttons. Keeps Input::update() headless-testable
// without linking GLFW into the test binary.
class IGlfwBackend {
public:
    virtual ~IGlfwBackend() = default;
    virtual int getKey(int key) const = 0;
    virtual int getMouseButton(int button) const = 0;
};

class RealGlfwBackend final : public IGlfwBackend {
public:
    explicit RealGlfwBackend(GLFWwindow* win) : win_(win) {}
    int getKey(int key) const override { return glfwGetKey(win_, key); }
    int getMouseButton(int button) const override { return glfwGetMouseButton(win_, button); }

private:
    GLFWwindow* win_ = nullptr;
};

class FakeGlfwBackend final : public IGlfwBackend {
public:
    void setKey(int key, int state) { keys_[key] = state; }
    void setMouseButton(int button, int state) { buttons_[button] = state; }

    int getKey(int key) const override {
        const auto it = keys_.find(key);
        return (it == keys_.end()) ? GLFW_RELEASE : it->second;
    }
    int getMouseButton(int button) const override {
        const auto it = buttons_.find(button);
        return (it == buttons_.end()) ? GLFW_RELEASE : it->second;
    }

private:
    std::unordered_map<int, int> keys_;
    std::unordered_map<int, int> buttons_;
};

} // namespace gs::app
