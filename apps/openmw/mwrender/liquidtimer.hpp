#ifndef OPENMW_MWRENDER_LIQUIDTIMER_H
#define OPENMW_MWRENDER_LIQUIDTIMER_H

#include <fstream>
#include <memory>

namespace osg
{
    class Drawable;
}

namespace MWRender
{
    struct LiquidTimings;

    // Opt-in main camera timestamp pairs. The update thread only consumes
    // completed records. The draw thread never waits for a query or does I/O.
    class LiquidTimer
    {
    public:
        LiquidTimer();
        ~LiquidTimer();
        void attach(osg::Drawable& drawable, unsigned pass) const;
        void drain();

    private:
        std::shared_ptr<LiquidTimings> mTimings;
        std::ofstream mFile;
    };
}
#endif
