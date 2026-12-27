#include "app/event_queue.hpp"
#include "app/input.hpp"
#include <GLFW/glfw3.h>

namespace gs::app {

void EventQueue::pushKey(int key, int action, int mods) {
    if (!focused_) return;
    events_.push_back({Type::Key, key, action, mods, 0.0, 0.0});
}

void EventQueue::pushMouseButton(int button, int action) {
    if (!focused_) return;
    events_.push_back({Type::MouseButton, button, action, 0, 0.0, 0.0});
}

void EventQueue::pushCursor(double x, double y) {
    if (!focused_) return;
    events_.push_back({Type::Cursor, 0, 0, 0, x, y});
}

void EventQueue::pushScroll(double xoffset, double yoffset) {
    if (!focused_) return;
    events_.push_back({Type::Scroll, 0, 0, 0, xoffset, yoffset});
}

void EventQueue::pushFocus(bool focused) {
    focused_ = focused;
    // Anything queued before a focus change belongs to the old window state and
    // must never run after resetInteraction() has cleaned up.
    clear();
    for (bool& b : canvasButtons_) b = false;
    events_.push_back({Type::Focus, focused ? 1 : 0, 0, 0, 0.0, 0.0});
}

void EventQueue::pushChar(unsigned int c) {
    if (!focused_) return;
    events_.push_back({Type::Char, int(c), 0, 0, 0.0, 0.0});
}

void EventQueue::clear() {
    events_.clear();
    head_ = 0;
}

void EventQueue::dispatch(Input& input, bool uiWantsMouse, bool uiWantsKeyboard) {
    while (!empty()) {
        const Event e = events_[head_++];
        switch (e.type) {
            case Type::Focus:
                if (e.a) input.onFocusGained();
                else input.onFocusLost();
                break;
            case Type::Cursor:
                input.onCursor(e.x, e.y);
                break;
            case Type::MouseButton:
                if (e.a >= 0 && e.a < int(kMaxTrackedButtons)) {
                    if (e.b == GLFW_PRESS) {
                        // Only the first press of a still-held button sets ownership.
                        if (!canvasButtons_[e.a]) {
                            canvasButtons_[e.a] = !uiWantsMouse;
                            if (canvasButtons_[e.a]) input.onMouseButton(e.a, e.b);
                        }
                    } else {
                        if (canvasButtons_[e.a]) input.onMouseButton(e.a, e.b);
                        canvasButtons_[e.a] = false;
                    }
                }
                break;
            case Type::Scroll:
                if (!uiWantsMouse) input.onScroll(e.y);
                break;
            case Type::Key:
                if (!uiWantsKeyboard || e.a == GLFW_KEY_F1) input.onKey(e.a, e.b, e.c);
                break;
            case Type::Char:
                break;   // text characters belong to UI text fields, not the canvas
        }
    }
    clear();
}

} // namespace gs::app
