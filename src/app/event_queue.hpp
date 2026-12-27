#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace gs::app {

class Input;

// Buffers GLFW callbacks and replays them after the UI has had a chance to
// consume them. GL-free; uses only integer key and button codes.
class EventQueue {
public:
    enum class Type { Key, MouseButton, Cursor, Scroll, Focus, Char };

    struct Event {
        Type type;
        int a = 0;      // key code, mouse button, char code, or 1/0 for focus
        int b = 0;      // action
        int c = 0;      // modifier bits
        double x = 0.0; // cursor x or scroll x
        double y = 0.0; // cursor y or scroll y
    };

    void pushKey(int key, int action, int mods);
    void pushMouseButton(int button, int action);
    void pushCursor(double x, double y);
    void pushScroll(double xoffset, double yoffset);
    void pushFocus(bool focused);
    void pushChar(unsigned int c);

    bool empty() const { return head_ >= events_.size(); }
    const std::vector<Event>& pending() const { return events_; }

    // Replay buffered events to the 3D scene. Mouse presses delivered to the canvas
    // also deliver their release there, so a drag cannot stick when the pointer ends
    // over a panel. The first press of a held button decides who owns it.
    void dispatch(Input& input, bool uiWantsMouse, bool uiWantsKeyboard);
    void clear();

private:
    static constexpr std::size_t kMaxTrackedButtons = 8;
    std::vector<Event> events_;
    std::size_t head_ = 0;
    bool focused_ = true;
    bool canvasButtons_[kMaxTrackedButtons] = {false, false, false, false,
                                               false, false, false, false};
};

} // namespace gs::app
