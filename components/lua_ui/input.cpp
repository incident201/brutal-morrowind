#include "input.hpp"

#include "widget.hpp"

#include <MyGUI_IUnlinkWidget.h>
#include <MyGUI_ScrollView.h>
#include <MyGUI_WidgetManager.h>

#include <algorithm>
#include <cmath>

namespace LuaUi
{
    namespace
    {
        class ScopedScrollViewGuard final : public MyGUI::IUnlinkWidget
        {
        public:
            explicit ScopedScrollViewGuard(MyGUI::ScrollView* scroll)
                : mScroll(scroll)
            {
                if (mScroll)
                {
                    if (auto* manager = MyGUI::WidgetManager::getInstancePtr())
                    {
                        manager->registerUnlinker(this);
                        mRegistered = true;
                    }
                }
            }

            ~ScopedScrollViewGuard() override
            {
                if (mRegistered)
                {
                    if (auto* manager = MyGUI::WidgetManager::getInstancePtr())
                        manager->unregisterUnlinker(this);
                }
            }

            ScopedScrollViewGuard(const ScopedScrollViewGuard&) = delete;
            ScopedScrollViewGuard& operator=(const ScopedScrollViewGuard&) = delete;

            void _unlinkWidget(MyGUI::Widget* widget) override
            {
                if (widget == mScroll)
                    mScroll = nullptr;
            }

            MyGUI::ScrollView* get() const { return mScroll; }

        private:
            MyGUI::ScrollView* mScroll;
            bool mRegistered = false;
        };
    }

    void dispatchMouseWheel(MyGUI::Widget* widget, float left, float top, float x, float y)
    {
        while (widget)
        {
            if (auto* ext = dynamic_cast<WidgetExtension*>(widget))
            {
                MyGUI::ScrollView* scroll = nullptr;
                if (y != 0.f)
                {
                    for (MyGUI::Widget* parent = widget->getParent(); parent; parent = parent->getParent())
                    {
                        if (auto* candidate = parent->castType<MyGUI::ScrollView>(false))
                        {
                            scroll = candidate;
                            break;
                        }
                    }
                }
                ScopedScrollViewGuard scrollGuard(scroll);
                ext->mouseWheel(widget, left, top, x, y);
                if (MyGUI::ScrollView* target = scrollGuard.get())
                {
                    const int viewHeight = target->getViewCoord().height;
                    const int canvasHeight = target->getCanvasSize().height;
                    if (canvasHeight > viewHeight)
                    {
                        MyGUI::IntPoint offset = target->getViewOffset();
                        const int minTop = viewHeight - canvasHeight;
                        const int delta = static_cast<int>(std::lround(y * 48.f));
                        offset.top = std::clamp(offset.top + delta, minTop, 0);
                        target->setViewOffset(offset);
                    }
                }
                break;
            }
            widget = widget->getParent();
        }
    }
}
