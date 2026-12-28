#ifndef OPENMW_MWRENDER_CUTSURFACE_H
#define OPENMW_MWRENDER_CUTSURFACE_H

#include <osg/Geometry>

#include <array>
#include <functional>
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
        void releaseGLObjects(osg::State* state = nullptr) const override;
        void resizeGLObjectBuffers(unsigned int maxSize) override;
        void accept(osg::NodeVisitor& visitor) override;
        void accept(osg::PrimitiveFunctor& functor) const override;
        void accept(osg::PrimitiveIndexFunctor& functor) const override;
        bool applyToDrawBuffers(const std::function<void(osg::Geometry&)>& fn);
        virtual bool isCullEnabled() const { return true; }

    protected:
        CutSurface() = default;
        CutSurface(const CutSurface& copy, const osg::CopyOp& op)
            : osg::Geometry(copy, op)
        {
        }

        virtual bool pose(osg::Geometry* buffer, unsigned frame) const = 0;
        virtual bool isPoseUnchanged(unsigned frame) const { return false; }

    private:
        friend class CutRim;
        osg::Geometry* drawBuffer(unsigned frame);
        osg::Geometry* pickBuffer() const;

        mutable std::mutex mMutex;
        std::array<osg::ref_ptr<osg::Geometry>, 3> mDraw;
        unsigned mLastTraversal = sQuery;
        std::size_t mLastBufferIndex = 3;
        bool mForcePose = false;
        std::uint64_t mPoseRevision = 0;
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
        void refreshStateSet();
        void accept(osg::NodeVisitor& visitor) override;
        void accept(osg::PrimitiveFunctor&) const override {}
        void accept(osg::PrimitiveIndexFunctor&) const override {}
        bool isCullEnabled() const override;

    private:
        bool pose(osg::Geometry* buffer, unsigned frame) const override;
        bool isPoseUnchanged(unsigned frame) const override;
        struct Patch
        {
            osg::ref_ptr<osg::Geometry> skin;
            std::vector<unsigned> corners;
            mutable std::uint64_t lastPoseRevision = 0;
        };
        std::vector<Patch> mPatches;
    };
}

#endif
