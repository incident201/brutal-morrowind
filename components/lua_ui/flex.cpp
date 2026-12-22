#include "flex.hpp"

namespace LuaUi
{
    void LuaFlex::updateProperties()
    {
        mGap = propertyValue("gap", 0);
        mWrap = propertyValue("wrap", false);
        mHorizontal = propertyValue("horizontal", false);
        mAutoSized = propertyValue("autoSize", true);
        mAutoWidth = propertyValue("autoSizeWidth", true);
        mAlign = propertyValue("align", Alignment::Start);
        mArrange = propertyValue("arrange", Alignment::Start);
        WidgetExtension::updateProperties();
    }

    namespace
    {
        int alignSize(int container, int content, Alignment alignment)
        {
            switch (alignment)
            {
                case Alignment::Start:
                    return 0;
                case Alignment::Center:
                    return (container - content) / 2;
                case Alignment::End:
                    return container - content;
            }
            return 0;
        }

        float getGrow(WidgetExtension* w)
        {
            return std::max(0.0f, w->externalValue("grow", 0.0f));
        }
    }

    void LuaFlex::updateChildren()
    {
        const auto& flexChildren = children();

        MyGUI::IntSize childrenSize;
        if (mAutoSized)
        {
            int measuredPrimary = 0;
            int measuredSecondary = 0;
            bool isFirst = true;
            for (auto* w : flexChildren)
            {
                w->clearForced();
                const MyGUI::IntSize size = w->calculateSize();
                measuredPrimary += primary(size) + (isFirst ? 0 : mGap);
                measuredSecondary = std::max(measuredSecondary, secondary(size));
                isFirst = false;
            }
            primary(childrenSize) = measuredPrimary;
            secondary(childrenSize) = measuredSecondary;
            mChildrenSize = childrenSize;
        }

        MyGUI::IntSize flexSize = calculateSize();

        int currentSecondaryAxisPosition = 0;
        size_t widgetIndex = 0;
        MyGUI::IntSize finalChildrenSize;
        std::vector<MyGUI::IntSize> trackSizes;

        while (widgetIndex < flexChildren.size())
        {
            const size_t trackStart = widgetIndex;
            int primaryAxisSize = 0;
            int primaryAxisSizeRemaining = primary(flexSize);
            int secondaryAxisSize = 0;
            float totalPrimaryGrow = 0;

            while (widgetIndex < flexChildren.size())
            {
                auto* w = flexChildren[widgetIndex];
                w->clearForced();

                const MyGUI::IntSize size = w->calculateSize();
                const int childPrimary = primary(size);
                const int childSecondary = secondary(size);
                const bool notFirstOnTrack = (widgetIndex > trackStart);
                const int primaryToAdd = childPrimary + (notFirstOnTrack ? mGap : 0);

                if (!mAutoSized && mWrap && notFirstOnTrack && primaryAxisSizeRemaining < primaryToAdd)
                    break;

                primaryAxisSize += primaryToAdd;
                primaryAxisSizeRemaining -= primaryToAdd;
                secondaryAxisSize = std::max(childSecondary, secondaryAxisSize);
                totalPrimaryGrow += getGrow(w);
                widgetIndex++;
            }
            primaryAxisSizeRemaining = std::max(0, primaryAxisSizeRemaining);

            // Keeping a constant total here ensures widgets that use grow don't use the
            // changing 'primaryAxisSizeRemaining' (which shrinks as we take off grown amounts).
            const int totalPrimaryAxisSizeRemaining = primaryAxisSizeRemaining;
            const int trackPrimarySizeAfterGrow
                = primaryAxisSize + (totalPrimaryGrow > 0 ? totalPrimaryAxisSizeRemaining : 0);
            const int primaryAxisChildrenShift = alignSize(primary(flexSize), trackPrimarySizeAfterGrow, mAlign);
            int currentPrimaryAxisPosition = primaryAxisChildrenShift;

            const size_t trackCount = widgetIndex - trackStart;
            trackSizes.resize(trackCount);
            bool trackSizeChanged = false;

            for (size_t j = trackStart; j < widgetIndex; ++j)
            {
                auto* w = flexChildren[j];
                MyGUI::IntPoint widgetPosition;
                const MyGUI::IntSize baseSize = w->calculateSize();
                MyGUI::IntSize widgetSize = baseSize;

                // Note: Grow is on the primary axis and stretch is "grow" on the cross/secondary axis
                const float widgetGrowFactor = getGrow(w);
                const float stretch = std::clamp(w->externalValue("stretch", 0.0f), 0.0f, 1.0f);
                bool forcePrimaryAxis = false;
                if (widgetGrowFactor > 0)
                {
                    const int pixelsToExpandBy = std::clamp(
                        static_cast<int>(
                            std::round((widgetGrowFactor / totalPrimaryGrow) * totalPrimaryAxisSizeRemaining)),
                        0, primaryAxisSizeRemaining);
                    primary(widgetSize) += pixelsToExpandBy;
                    primaryAxisSizeRemaining -= pixelsToExpandBy;
                    if (pixelsToExpandBy > 0)
                        forcePrimaryAxis = true;
                }

                const int stretchTargetSecondary = mWrap ? secondaryAxisSize : secondary(flexSize);
                const int stretchedSecondary = std::max(secondary(widgetSize),
                    std::clamp(
                        static_cast<int>(std::round(stretch * stretchTargetSecondary)), 0, stretchTargetSecondary));
                const bool forceSecondaryAxis = stretchedSecondary > secondary(widgetSize);
                secondary(widgetSize) = stretchedSecondary;

                primary(widgetPosition) = currentPrimaryAxisPosition;
                currentPrimaryAxisPosition += primary(widgetSize) + mGap;
                const int arrangeTargetSecondary = mWrap ? secondaryAxisSize : secondary(flexSize);
                secondary(widgetPosition)
                    = currentSecondaryAxisPosition + alignSize(arrangeTargetSecondary, secondary(widgetSize), mArrange);

                if (forcePrimaryAxis)
                {
                    if (mHorizontal)
                        w->forceWidth(widgetSize.width);
                    else
                        w->forceHeight(widgetSize.height);
                }
                if (forceSecondaryAxis)
                {
                    if (mHorizontal)
                        w->forceHeight(widgetSize.height);
                    else
                        w->forceWidth(widgetSize.width);
                }
                w->forcePosition(widgetPosition);
                w->updateCoord();

                const MyGUI::IntSize actualSize = w->calculateSize();
                trackSizes[j - trackStart] = actualSize;
                if (actualSize != widgetSize)
                    trackSizeChanged = true;
            }

            int actualTrackPrimary = primaryAxisSize;
            int actualTrackSecondary = secondaryAxisSize;
            if (trackSizeChanged)
            {
                actualTrackPrimary = 0;
                actualTrackSecondary = 0;
                for (size_t k = 0; k < trackCount; ++k)
                {
                    actualTrackPrimary += primary(trackSizes[k]) + (k > 0 ? mGap : 0);
                    actualTrackSecondary = std::max(actualTrackSecondary, secondary(trackSizes[k]));
                }
                int effectivePrimary = primary(flexSize);
                int effectiveSecondary = secondary(flexSize);
                if (mAutoSized)
                {
                    if (mHorizontal)
                    {
                        if (mAutoWidth)
                            effectivePrimary = std::max(effectivePrimary, actualTrackPrimary);
                        effectiveSecondary = std::max(effectiveSecondary, actualTrackSecondary);
                    }
                    else
                    {
                        effectivePrimary = std::max(effectivePrimary, actualTrackPrimary);
                        if (mAutoWidth)
                            effectiveSecondary = std::max(effectiveSecondary, actualTrackSecondary);
                    }
                }
                const int shiftedPrimary = alignSize(effectivePrimary, actualTrackPrimary, mAlign);
                int posPrimary = shiftedPrimary;
                const int arrangeTargetSecondary = mWrap ? actualTrackSecondary : effectiveSecondary;
                for (size_t k = 0; k < trackCount; ++k)
                {
                    auto* w = flexChildren[trackStart + k];
                    MyGUI::IntPoint pos;
                    primary(pos) = posPrimary;
                    posPrimary += primary(trackSizes[k]) + mGap;
                    secondary(pos)
                        = currentSecondaryAxisPosition + alignSize(arrangeTargetSecondary, secondary(trackSizes[k]), mArrange);
                    w->forcePosition(pos);
                    w->updateSelfPosition(trackSizes[k]);
                }
            }

            primary(finalChildrenSize) = std::max(primary(finalChildrenSize), actualTrackPrimary);
            secondary(finalChildrenSize)
                += actualTrackSecondary + (currentSecondaryAxisPosition > 0 ? mGap : 0);
            currentSecondaryAxisPosition += actualTrackSecondary + mGap;
        }

        if (mAutoSized)
            mChildrenSize = finalChildrenSize;
        WidgetExtension::updateChildren();
    }

    MyGUI::IntSize LuaFlex::childScalingSize() const
    {
        // Call the base method to prevent relativeSize feedback loop
        MyGUI::IntSize size = WidgetExtension::calculateSize();
        if (mAutoSized)
            primary(size) = 0;
        return size;
    }

    MyGUI::IntSize LuaFlex::calculateSize() const
    {
        MyGUI::IntSize size = WidgetExtension::calculateSize();
        if (mAutoSized)
        {
            if (mAutoWidth)
                size.width = std::max(size.width, mChildrenSize.width);
            size.height = std::max(size.height, mChildrenSize.height);
        }
        return size;
    }

    void LuaFlex::updateCoord()
    {
        updateVisible();
        updateChildren();
        updateSelfCoord();
        updateTemplateChildrenCoord();
    }

    const std::vector<std::string_view>& LuaFlex::allUsedProperties() const
    {
        static std::vector<std::string_view> usedProps = std::invoke([this] {
            std::vector<std::string_view> props = { "horizontal", "autoSize", "autoSizeWidth", "arrange", "align", "gap", "wrap" };
            auto baseProps = WidgetExtension::allUsedProperties();
            props.insert(props.end(), baseProps.begin(), baseProps.end());
            return props;
        });
        return usedProps;
    }
}
