module;
#include <algorithm>
#include <cstddef>
#include <string>

module rush.engine.ui;

import rush.engine.core;
import rush.engine.render;
import rush.engine.input;

namespace apex {
namespace {

constexpr Color kFocus{0.55f, 0.85f, 1.f, 1.f};
constexpr Color kRow{0.79f, 0.84f, 0.91f, 1.f};
constexpr Color kDisabled{0.48f, 0.52f, 0.59f, 1.f};
constexpr Color kFieldBg{0.14f, 0.15f, 0.18f, 1.f};
constexpr Color kFieldFocus{0.25f, 0.45f, 0.6f, 1.f};
constexpr Color kPanel{0.02f, 0.04f, 0.09f, 0.70f};

bool IsFocusable(UiKind kind) {
    return kind == UiKind::Button || kind == UiKind::Value || kind == UiKind::Digits ||
           kind == UiKind::TextField;
}

const UiWidget* Focused(const UiScreen& screen) {
    if (screen.cursor < 0 || screen.cursor >= static_cast<int>(screen.widgets.size())) return nullptr;
    return &screen.widgets[static_cast<std::size_t>(screen.cursor)];
}

// Step the focus over focusable rows in `dir` (+1/-1). With
// `UiScreen::wrapFocus` the walk continues from the opposite end, which is
// what the existing menus do ((cursor+1) % rows); a screen that should stop
// at the ends just clears the flag.
void MoveFocus(UiScreen& screen, int dir) {
    const int count = static_cast<int>(screen.widgets.size());
    if (count == 0) return;
    const auto focusableAt = [&](int i) {
        const UiWidget& widget = screen.widgets[static_cast<std::size_t>(i)];
        return IsFocusable(widget.kind) && widget.enabled;
    };
    for (int i = screen.cursor + dir; i >= 0 && i < count; i += dir) {
        if (focusableAt(i)) {
            screen.cursor = i;
            return;
        }
    }
    if (!screen.wrapFocus) return;
    // Wrap: enter the list from the other end and stop at the first row that
    // can take focus; if none can, keep the current focus instead of parking
    // it on a static row.
    for (int i = dir > 0 ? 0 : count - 1; i != screen.cursor && i >= 0 && i < count; i += dir) {
        if (focusableAt(i)) {
            screen.cursor = i;
            return;
        }
    }
}

void AppendText(UiWidget& widget, const char* text, int len) {
    const std::size_t maxLen =
        widget.digits > 0 ? static_cast<std::size_t>(widget.digits) : static_cast<std::size_t>(16);
    for (int i = 0; i < len; ++i) {
        const char c = text[i];
        // Printable ASCII only: the engine has no font for anything else and a
        // silently dropped glyph is worse than a rejected keystroke.
        if (c < 32 || c > 126) continue;
        if (widget.value.size() >= maxLen) break;
        widget.value.push_back(c);
    }
}

}  // namespace

void UiController::ResetFocus(UiScreen& screen) {
    screen.cursor = 0;
    for (int i = 0; i < static_cast<int>(screen.widgets.size()); ++i) {
        if (IsFocusable(screen.widgets[static_cast<std::size_t>(i)].kind) &&
            screen.widgets[static_cast<std::size_t>(i)].enabled) {
            screen.cursor = i;
            break;
        }
    }
    for (UiWidget& widget : screen.widgets) widget.focused = false;
    if (const int c = screen.cursor; c >= 0 && c < static_cast<int>(screen.widgets.size())) {
        screen.widgets[static_cast<std::size_t>(c)].focused = true;
    }
}

struct PanelLayout { float x, column, content; };

static PanelLayout MeasurePanel(const UiScreen& screen, IRenderer& renderer) {
    const float w = static_cast<float>(renderer.ScreenWidth());
    // Screens that own their backdrop (LAN) keep their explicit positions.
    // Measure a single panel and fit both columns inside the safe area.
    float x = screen.x;
    float column = screen.valueColumnX;
    float content = renderer.MeasureText2D(screen.title, screen.titleSize).x;
    float labelWidth = 0.f, valueWidth = 0.f;
    for (const auto& row : screen.widgets) {
        labelWidth = std::max(labelWidth, renderer.MeasureText2D("> " + row.label, row.size).x);
        if (row.kind == UiKind::Value)
            valueWidth = std::max(valueWidth, renderer.MeasureText2D(row.value, row.size).x);
    }
    if (screen.dimBackground) {
        const float margin = std::min(32.f, w * .04f);
        if (valueWidth > 0.f) {
            column = std::max(labelWidth + 16.f, column - valueWidth);
            content = std::max(content, column + valueWidth);
        }
        content = std::max(content, labelWidth);
        x = std::max(margin, (w - content) * .5f);
    }
    return {x, column, content};
}

static void PointerInput(UiScreen& screen, InputState& in, IRenderer& renderer) {
    const auto& p = in.pointer;
    in.menuBack |= p.back;
    if (!p.moved && !p.pressed && !p.wheel) return;
    const auto panel = MeasurePanel(screen, renderer);
    const float dx = p.x - panel.x;
    float y = screen.rowStartY;
    for (int i = 0; i < static_cast<int>(screen.widgets.size()); ++i, y += screen.rowHeight) {
        auto& row = screen.widgets[i];
        if (!row.enabled || !IsFocusable(row.kind)) continue;
        const float dy = p.y - y;
        const float pad = std::max(0.f, (screen.rowHeight - row.size) * .35f);
        if (row.kind == UiKind::Digits && dy >= row.size + 8 && dy < row.size + 68 &&
            dx >= 0 && dx < 64 * row.digits) {
            row.subCursor = static_cast<int>(dx / 64);
            in.menuUp |= p.pressed || p.wheel > 0;
            in.menuDown |= p.wheel < 0;
        } else {
            const float height = row.kind == UiKind::TextField ? row.size + 52.f : row.size + pad;
            if (dy < -pad || dy >= height || dx < -8 || dx > panel.content + 12) continue;
            if (row.kind == UiKind::Value) {
                in.menuLeft |= p.wheel < 0 || (p.pressed && dx < panel.content * .5f);
                in.menuRight |= p.wheel > 0 || (p.pressed && dx >= panel.content * .5f);
            } else {
                in.menuSelect |= p.pressed;
            }
        }
        screen.cursor = i;
        return;
    }
}

UiAction UiController::Update(UiScreen& screen, const InputState& input, IRenderer* renderer) {
    InputState in = input;
    if (renderer) PointerInput(screen, in, *renderer);
    UiAction action;
    if (screen.widgets.empty()) return action;

    const UiWidget* focused = Focused(screen);
    if (!focused || !IsFocusable(focused->kind)) ResetFocus(screen);

    for (UiWidget& widget : screen.widgets) widget.focused = false;
    UiWidget& current = screen.widgets[static_cast<std::size_t>(screen.cursor)];
    current.focused = true;

    if (in.menuBack) {
        action.kind = UiActionKind::Back;
        return action;
    }

    switch (current.kind) {
        case UiKind::TextField: {
            bool edited = false;
            if (in.textLen > 0) {
                AppendText(current, in.text, in.textLen);
                edited = true;
            }
            if (in.textBackspace && !current.value.empty()) {
                current.value.pop_back();
                edited = true;
            }
            if (edited) {
                action.kind = UiActionKind::TextChanged;
                action.id = current.id;
                return action;   // typing wins the frame; Enter can wait one frame
            }
            if (in.menuSelect) {
                action.kind = UiActionKind::Activate;
                action.id = current.id;
            }
            // Navigation keys are part of the text, not focus movement.
            return action;
        }
        case UiKind::Digits: {
            const int digitCount = std::max(1, current.digits);
            if (in.menuLeft) current.subCursor = (current.subCursor + digitCount - 1) % digitCount;
            if (in.menuRight) current.subCursor = (current.subCursor + 1) % digitCount;
            if (in.menuUp || in.menuDown) {
                if (current.value.size() < static_cast<std::size_t>(digitCount)) {
                    current.value.resize(static_cast<std::size_t>(digitCount), '0');
                }
                char& digit = current.value[static_cast<std::size_t>(current.subCursor)];
                const int step = in.menuUp ? 1 : 9;   // wrap 0..9
                digit = static_cast<char>('0' + ((digit - '0' + step) % 10));
                action.kind = in.menuUp ? UiActionKind::AdjustRight : UiActionKind::AdjustLeft;
                action.id = current.id;
                action.delta = digit - '0';
                return action;
            }
            if (in.menuSelect) {
                action.kind = UiActionKind::Activate;
                action.id = current.id;
            }
            return action;
        }
        case UiKind::Value: {
            if (in.menuLeft || in.menuRight) {
                action.kind = in.menuLeft ? UiActionKind::AdjustLeft : UiActionKind::AdjustRight;
                action.id = current.id;
                action.delta = in.menuLeft ? -1 : 1;
                return action;
            }
            break;
        }
        case UiKind::Button: {
            if (in.menuSelect) {
                action.kind = UiActionKind::Activate;
                action.id = current.id;
                return action;
            }
            break;
        }
        default:
            break;
    }

    if (in.menuUp) MoveFocus(screen, -1);
    if (in.menuDown) MoveFocus(screen, +1);
    if (in.menuUp || in.menuDown) {
        for (UiWidget& widget : screen.widgets) widget.focused = false;
        screen.widgets[static_cast<std::size_t>(screen.cursor)].focused = true;
    }
    return action;
}

void UiController::Draw(const UiScreen& screen, IRenderer& renderer) const {
    const float w = static_cast<float>(renderer.ScreenWidth());
    const float h = static_cast<float>(renderer.ScreenHeight());
    const auto [x, column, content] = MeasurePanel(screen, renderer);
    if (screen.dimBackground) {
        const float margin = std::min(32.f, w * .04f);
        const float top = std::max(0.f, screen.y - 20.f);
        const float bottom = screen.rowStartY + screen.rowHeight * screen.widgets.size() + 12.f;
        renderer.DrawRect2D(0.f, 0.f, w, h, {0.02f, 0.04f, 0.09f, 0.40f});
        renderer.DrawRect2D(x - margin, top, content + 2 * margin, bottom - top, kPanel);
        renderer.DrawRect2D(x - margin, top, content + 2 * margin, 3.f, kFocus);
    }
    if (!screen.title.empty()) {
        renderer.DrawText2D(screen.title, x, screen.y, screen.titleSize, Color::White());
    }

    float y = screen.rowStartY;
    for (const UiWidget& widget : screen.widgets) {
        const Color base = widget.customColor
                               ? widget.color
                               : (widget.enabled ? kRow : kDisabled);
        const Color color = widget.focused && widget.enabled ? kFocus : base;
        if (widget.focused && widget.enabled && IsFocusable(widget.kind)) {
            const float pad = std::max(0.f, (screen.rowHeight - widget.size) * .35f);
            const float label = renderer.MeasureText2D("> " + widget.label, widget.size).x;
            const float value = widget.kind == UiKind::Value
                ? column + renderer.MeasureText2D(widget.value, widget.size).x : 0.f;
            const float width = std::min(w - x, std::max(label, value) + 20.f);
            renderer.DrawRect2D(x - 8.f, y - pad, width, widget.size + 2.f * pad,
                                {0.11f, 0.31f, 0.49f, 0.72f});
            renderer.DrawRect2D(x - 8.f, y - pad, 3.f, widget.size + 2.f * pad, kFocus);
        }
        switch (widget.kind) {
            case UiKind::Header:
                renderer.DrawText2D(widget.label, x, y, widget.size, base);
                break;
            case UiKind::Label:
                renderer.DrawText2D(widget.label, x, y, widget.size, color);
                break;
            case UiKind::Button:
                renderer.DrawText2D((widget.focused ? "> " : "  ") + widget.label, x, y,
                                    widget.size, color);
                break;
            case UiKind::Value:
                renderer.DrawText2D((widget.focused ? "> " : "  ") + widget.label, x, y,
                                    widget.size, color);
                renderer.DrawText2D(widget.value, x + column, y, widget.size,
                                    widget.focused ? kFocus : Color::White());
                break;
            case UiKind::Digits: {
                renderer.DrawText2D(widget.label, x, y, widget.size, color);
                const float boxY = y + widget.size + 8.f;
                for (int i = 0; i < std::max(1, widget.digits); ++i) {
                    const bool sel = widget.focused && i == widget.subCursor;
                    const bool has = i < static_cast<int>(widget.value.size());
                    const char digit = has ? widget.value[static_cast<std::size_t>(i)] : '0';
                    renderer.DrawRect2D(x + 64.f * i, boxY, 52.f, 60.f,
                                        sel ? kFieldFocus : kFieldBg);
                    const std::string one(1, digit);
                    renderer.DrawText2D(one, x + 16.f + 64.f * i, boxY + 10.f,
                                        widget.size + 12, Color::White());
                }
                break;
            }
            case UiKind::TextField: {
                renderer.DrawText2D(widget.label, x, y, widget.size, color);
                const float boxY = y + widget.size + 8.f;
                const float boxW = std::max(220.f, 18.f * static_cast<float>(widget.digits));
                renderer.DrawRect2D(x, boxY, boxW, 44.f,
                                    widget.focused ? kFieldFocus : kFieldBg);
                renderer.DrawText2D(widget.value + (widget.focused ? "_" : ""),
                                    x + 12.f, boxY + 10.f, widget.size, Color::White());
                break;
            }
        }
        y += screen.rowHeight;
    }

    if (!screen.hint.empty()) {
        const float hintWidth = renderer.MeasureText2D(screen.hint, 18).x;
        const float left = screen.dimBackground ? (w - hintWidth) * .5f : x;
        renderer.DrawRect2D(left - 8.f, h - 64.f, hintWidth + 16.f, 26.f, kPanel);
        renderer.DrawText2D(screen.hint, left, h - 60.f, 18, kRow);
    }
}

}  // namespace apex
