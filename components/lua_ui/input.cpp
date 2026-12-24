#include "input.hpp"

#include "widget.hpp"

#include <MyGUI_ScrollView.h>

#include <algorithm>
#include <cmath>

namespace LuaUi
{
    void dispatchMouseWheel(MyGUI::Widget* widget, float left, float top, float x, float y)
    {
        while (widget)
        {
            if (auto* ext = dynamic_cast<WidgetExtension*>(widget))
            {
                ext->mouseWheel(widget, left, top, x, y);
                if (y != 0.f)
                {
                    for (MyGUI::Widget* parent = widget->getParent(); parent; parent = parent->getParent())
                    {
                        if (auto* scroll = parent->castType<MyGUI::ScrollView>(false))
                        {
                            const int viewHeight = scroll->getViewCoord().height;
                            const int canvasHeight = scroll->getCanvasSize().height;
                            if (canvasHeight > viewHeight)
                            {
                                MyGUI::IntPoint offset = scroll->getViewOffset();
                                const int minTop = viewHeight - canvasHeight;
                                const int delta = static_cast<int>(std::lround(y * 48.f));
                                offset.top = std::clamp(offset.top + delta, minTop, 0);
                                scroll->setViewOffset(offset);
                            }
                            break;
                        }
                    }
                }
                break;
            }
            widget = widget->getParent();
        }
    }
}
