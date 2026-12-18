#ifndef OPENMW_MWRENDER_CUTSURFACE_H
#define OPENMW_MWRENDER_CUTSURFACE_H

#include <osg/Geometry>

#include <array>
#include <mutex>
#include <span>
#include <vector>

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
        friend class CutRim;
        osg::Geometry* drawBuffer(unsigned frame);
        osg::Geometry* pickBuffer() const;

        mutable std::mutex mMutex;
        std::array<osg::ref_ptr<osg::Geometry>, 3> mDraw;
        unsigned mLastTraversal = sQuery;
        mutable osg::ref_ptr<osg::Geometry> mPick;
    };

    // One thin decal per independently moving piece. Each corner refers
    // directly to its clipped skin triangle, including the moving seam.
    class CutRim final : public CutSurface
    {
    public:
        CutRim();
        CutRim(const CutRim& copy, const osg::CopyOp& op);
        META_Object(MWRender, CutRim)

        void add(osg::Geometry& skin, const osg::Matrixd& toPose, std::span<const osg::Vec3f> contour,
            const osg::Vec3f& center, const osg::Vec3f& u, const osg::Vec3f& v, float radius, float phase);
        void attach(osg::Group& parent);
        void accept(osg::NodeVisitor& visitor) override;
        void accept(osg::PrimitiveFunctor&) const override {}
        void accept(osg::PrimitiveIndexFunctor&) const override {}

    private:
        bool pose(osg::Geometry* buffer, unsigned frame) const override;
        struct Patch
        {
            osg::ref_ptr<osg::Geometry> skin;
            std::vector<unsigned> corners;
        };
        std::vector<Patch> mPatches;
    };
}

#endif
