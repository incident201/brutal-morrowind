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
        bool hasTrack = false;
        std::vector<MyGUI::IntSize> naturalSizes;
        std::vector<MyGUI::IntSize> prevSizes;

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
            naturalSizes.resize(trackCount);
            prevSizes.resize(trackCount);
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

                const bool forcedWidth = mHorizontal ? forcePrimaryAxis : forceSecondaryAxis;
                const bool forcedHeight = mHorizontal ? forceSecondaryAxis : forcePrimaryAxis;
                if (forcedWidth)
                    w->forceWidth(widgetSize.width);
                if (forcedHeight)
                    w->forceHeight(widgetSize.height);
                w->forcePosition(widgetPosition);
                w->updateCoord();

                const MyGUI::IntSize actualSize = w->calculateSize();
                prevSizes[j - trackStart] = actualSize;
                // Recover natural (un-grown, un-stretched) size so mChildrenSize and re-layout aren't inflated.
                MyGUI::IntSize natSize = actualSize;
                if (forcedWidth && actualSize.width == widgetSize.width)
                    natSize.width = baseSize.width;
                if (forcedHeight && actualSize.height == widgetSize.height)
                    natSize.height = baseSize.height;
                naturalSizes[j - trackStart] = natSize;
                if (actualSize != widgetSize)
                    trackSizeChanged = true;
            }

            if (!trackSizeChanged)
            {
                primary(finalChildrenSize) = std::max(primary(finalChildrenSize), primaryAxisSize);
                secondary(finalChildrenSize) += secondaryAxisSize + (hasTrack ? mGap : 0);
                hasTrack = true;
                currentSecondaryAxisPosition += secondaryAxisSize + mGap;
                continue;
            }

            // Re-layout this track (and re-wrap into sub-tracks when wrap=true) using actual natural sizes,
            // updating only widget coords/templates without recursing into flex children again.
            size_t subIndex = 0;
            while (subIndex < trackCount)
            {
                const size_t subStart = subIndex;
                int subPrimary = 0;
                int subRemaining = primary(flexSize);
                int subSecondary = 0;
                float subTotalGrow = 0;

                while (subIndex < trackCount)
                {
                    const MyGUI::IntSize& nat = naturalSizes[subIndex];
                    const bool notFirst = (subIndex > subStart);
                    const int primaryToAdd = primary(nat) + (notFirst ? mGap : 0);
                    if (!mAutoSized && mWrap && notFirst && subRemaining < primaryToAdd)
                        break;
                    subPrimary += primaryToAdd;
                    subRemaining -= primaryToAdd;
                    subSecondary = std::max(subSecondary, secondary(nat));
                    subTotalGrow += getGrow(flexChildren[trackStart + subIndex]);
                    subIndex++;
                }

                // Use the flex's own configured/forced base size rather than flexSize,
                // because flexSize includes pre-reflow mChildrenSize (e.g. a wrapped
                // label that shrank from 2 lines to 1 line after receiving grown width).
                const MyGUI::IntSize baseFlexSize = WidgetExtension::calculateSize();
                int effectivePrimary = primary(baseFlexSize);
                int effectiveSecondary = secondary(baseFlexSize);
                if (mAutoSized)
                {
                    if (mHorizontal)
                    {
                        if (mAutoWidth)
                            effectivePrimary = std::max(effectivePrimary, subPrimary);
                        effectiveSecondary = std::max(effectiveSecondary, subSecondary);
                    }
                    else
                    {
                        effectivePrimary = std::max(effectivePrimary, subPrimary);
                        if (mAutoWidth)
                            effectiveSecondary = std::max(effectiveSecondary, subSecondary);
                    }
                }
                else
                {
                    effectivePrimary = primary(flexSize);
                    effectiveSecondary = secondary(flexSize);
                }

                int growRemaining = std::max(0, effectivePrimary - subPrimary);
                const int totalGrowRemaining = growRemaining;
                const int subPrimaryAfterGrow = subPrimary + (subTotalGrow > 0 ? totalGrowRemaining : 0);
                int posPrimary = alignSize(effectivePrimary, subPrimaryAfterGrow, mAlign);
                const int stretchTarget = mWrap ? subSecondary : effectiveSecondary;
                const int arrangeTarget = mWrap ? subSecondary : effectiveSecondary;

                for (size_t k = subStart; k < subIndex; ++k)
                {
                    auto* w = flexChildren[trackStart + k];
                    MyGUI::IntSize newSize = naturalSizes[k];
                    const float grow = getGrow(w);
                    const float stretch = std::clamp(w->externalValue("stretch", 0.0f), 0.0f, 1.0f);
                    bool forcePrimaryAxis = false;
                    if (grow > 0)
                    {
                        const int expand = std::clamp(
                            static_cast<int>(std::round((grow / subTotalGrow) * totalGrowRemaining)), 0,
                            growRemaining);
                        primary(newSize) += expand;
                        growRemaining -= expand;
                        if (expand > 0)
                            forcePrimaryAxis = true;
                    }
                    const int stretched = std::max(secondary(newSize),
                        std::clamp(static_cast<int>(std::round(stretch * stretchTarget)), 0, stretchTarget));
                    const bool forceSecondaryAxis = stretched > secondary(newSize);
                    secondary(newSize) = stretched;

                    MyGUI::IntPoint pos;
                    primary(pos) = posPrimary;
                    posPrimary += primary(newSize) + mGap;
                    secondary(pos) = currentSecondaryAxisPosition + alignSize(arrangeTarget, secondary(newSize), mArrange);

                    w->clearForced();
                    if (mHorizontal ? forcePrimaryAxis : forceSecondaryAxis)
                        w->forceWidth(newSize.width);
                    if (mHorizontal ? forceSecondaryAxis : forcePrimaryAxis)
                        w->forceHeight(newSize.height);
                    w->forcePosition(pos);

                    if (newSize != prevSizes[k])
                        w->updateCoord();
                    else
                        w->updateSelfPosition(prevSizes[k]);
                }

                primary(finalChildrenSize) = std::max(primary(finalChildrenSize), subPrimary);
                secondary(finalChildrenSize) += subSecondary + (hasTrack ? mGap : 0);
                hasTrack = true;
                currentSecondaryAxisPosition += subSecondary + mGap;
            }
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
        updateTemplateSubtreeVisible();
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
