#ifndef OPENMW_MWRENDER_CUTSURFACE_H
#define OPENMW_MWRENDER_CUTSURFACE_H

#include <osg/Geometry>

#include <array>
#include <mutex>

namespace MWRender
{
    // A cut mesh is stored in the space of an animated bone. Its wrapper
    // contains the vertices at the time of the cut, used to rebuild materials.
    class CutSurface : public osg::Geometry
    {
    public:
        // Queries have no cull traversal and cannot share its cached sample.
        static constexpr unsigned sQuery = ~0u;

        void prepare();
        void invalidatePose();
        void accept(osg::NodeVisitor& visitor) override;
        void accept(osg::PrimitiveFunctor& functor) const override;
        void accept(osg::PrimitiveIndexFunctor& functor) const override;

    protected:
        CutSurface() = default;
        CutSurface(const CutSurface& copy, const osg::CopyOp& op)
            : osg::Geometry(copy, op)
        {
        }

        virtual bool pose(osg::Geometry* buffer, unsigned frame) const = 0;

    private:
        osg::Geometry* pickBuffer() const;

        mutable std::mutex mMutex;
        std::array<osg::ref_ptr<osg::Geometry>, 2> mDraw;
        unsigned mLastTraversal = sQuery;
        mutable osg::ref_ptr<osg::Geometry> mPick;
    };
}

#endif
