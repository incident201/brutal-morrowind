#ifndef OPENMW_COMPONENTS_NIFOSG_RIGGEOMETRY_H
#define OPENMW_COMPONENTS_NIFOSG_RIGGEOMETRY_H

#include "surfacedecals.hpp"

#include <osg/Geometry>
#include <osg/Matrixf>
#include <osg/Vec3d>
#include <osg/observer_ptr>

#include <array>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <string_view>

namespace osgUtil
{
    class CullVisitor;
}

namespace SceneUtil
{
    class BatchReadGuard;
    class Skeleton;
    class Bone;
    struct DynamicSkinBatch;

    // Evaluates Transform nodes along path regardless of NodeMask, so hidden
    // original body-part roots (such as Better Bodies' offset Chest/Groin/Neck
    // nodes) still contribute their exact transform during CPU skin snapshots.
    osg::Matrix computeLocalToWorldUnmasked(const osg::NodePath& path, bool ignoreCameras = true);

    // TODO: This class has a lot of issues.
    // - We require too many workarounds to ensure safety.
    // - mSourceGeometry should be const, but can not be const because of a use case in shadervisitor.cpp.
    // - We create useless mGeometry clones in template RigGeometries.
    // - We do not support compileGLObjects.
    // - We duplicate some code in MorphGeometry.

    /// @brief Mesh skinning implementation.
    /// @note A RigGeometry may be attached directly to a Skeleton, or somewhere below a Skeleton.
    /// Note though that the RigGeometry ignores any transforms below the Skeleton, so the attachment point is not that
    /// important.
    /// @note The internal Geometry used for rendering is double buffered, this allows updates to be done in a thread
    /// safe way while not compromising rendering performance. This is crucial when using osg's default threading model
    /// of DrawThreadPerContext.
    class RigGeometry : public osg::Drawable
    {
    public:
        RigGeometry();
        RigGeometry(const RigGeometry& copy, const osg::CopyOp& copyop);

        META_Object(SceneUtil, RigGeometry)

        // Currently empty as this is difficult to implement. Technically we would need to compile both internal
        // geometries in separate frames but this method is only called once. Alternatively we could compile just the
        // static parts of the model.
        void compileGLObjects(osg::RenderInfo& renderInfo) const override {}

        struct BoneInfo
        {
            std::string mName;
            osg::BoundingSpheref mBoundSphere;
            osg::Matrixf mInvBindMatrix;
        };

        using BoneWeight = std::pair<size_t, float>;
        using BoneWeights = std::vector<BoneWeight>;

        struct BonePoseOverride
        {
            std::string anchor;
            osg::Matrixf relative;
            Bone* anchorNode = nullptr;
        };
        using BonePoseOverrides = std::map<std::string, BonePoseOverride>;
        void setBonePoseOverrides(BonePoseOverrides overrides);
        void clearBonePoseOverrides();
        std::vector<std::string> getInfluencingBoneNames() const;
        // The triangle number and point are from the same local-space
        // intersection against the last published skinning buffer.
        std::string_view getHitBone(unsigned primitive, const osg::Vec3d& point) const;
        std::vector<unsigned short> getVerticesInfluencedBy(std::string_view bone) const;
        void accumulateBoneWeights(std::string_view bone, std::vector<float>& weights) const;

        // Distal extent in the named bone's bind coordinates, for matching a garment cuff.
        std::optional<float> getBoneLocalMaxX(std::string_view bone) const;

        struct BoneVertex
        {
            std::string mBoneName;
            osg::Vec3f mPosition;
            float mWeight = 0.f;
            unsigned short mIndex = 0; // original vertex, including UV duplicates
        };

        // Evaluate skinned vertex positions at the supplied bone pose (typically template bind pose)
        // and assign each vertex to its highest-weight influencing bone. For
        // shared vertices, optionally append each bone's position before
        // blending. A membrane can move with more than one physical link.
        std::vector<BoneVertex> collectDominantBoneVertices(const osg::NodePath& path,
            const std::function<std::optional<osg::Matrixf>(std::string_view)>& boneWorld,
            std::vector<BoneVertex>* contributions = nullptr) const;

        // Per-instance sleeve fitting, for a loose garment worn by the first-person arms: pull
        // vertices toward the length of each named bone (its local X axis) by that bone's factor.
        void slimAroundBones(const std::map<std::string, float, std::less<>>& factors);
        // Drop the triangles wholly owned by these bones, for a body whose arms another model draws.
        void removeTrianglesOfBones(const std::vector<std::string>& bones);
        // First-person arm instance: keep triangles owned by these bones and
        // normalize their retained weights, so torso tracks cannot stretch a sleeve.
        void retainTrianglesOfBones(const std::vector<std::string>& bones);

        void setBoneInfo(std::vector<BoneInfo>&& bones);
        // Convert influences in bone and weight list per vertex format
        void setInfluences(const std::vector<BoneWeights>& influences);

        /// Initialize this geometry from the source geometry.
        /// @note The source geometry will not be modified.
        void setSourceGeometry(osg::ref_ptr<osg::Geometry> sourceGeom);

        void setTransform(osg::Matrixf&& transform);

        void setRootBone(std::string_view name);

        osg::ref_ptr<osg::Geometry> getSourceGeometry() const;
        struct EvaluatedSkin
        {
            osg::ref_ptr<osg::Vec3Array> positions;
            osg::ref_ptr<osg::Vec3Array> normals;
            osg::ref_ptr<osg::Vec4Array> tangents;
            osg::Array::Binding normalBinding = osg::Array::BIND_UNDEFINED;
        };
        /// Evaluate skinned vertex/normal/tangent arrays directly on the CPU from the
        /// skeleton's current bone transforms, without allocating any OSG Geometry or VBO.
        std::optional<EvaluatedSkin> evaluateCurrentSkin(osg::NodeVisitor* nv);

        /// Detached CPU workspace. Only the requested vertices and their
        /// normals are written, in the order supplied by the caller.
        struct SkinSamples
        {
            std::vector<osg::Vec3f> positions, normals;
            std::vector<osg::Matrixf> matrices;
            std::vector<unsigned short> slots;
        };
        /// Cached influence subset for a fixed vertex selection (e.g. a wet patch).
        struct SkinSubset
        {
            struct Group
            {
                std::uint32_t influence = 0;
                std::uint32_t first = 0;
                std::uint32_t count = 0;
            };
            std::weak_ptr<const void> data;
            std::size_t sourceVertices = 0;
            std::size_t sampleCount = 0;
            std::vector<std::uint16_t> bones;
            std::vector<Group> groups;
            std::vector<std::uint16_t> srcVertices;
            std::vector<std::uint16_t> dstSlots;
            std::vector<std::uint16_t> uninfluencedSrc;
            std::vector<std::uint16_t> uninfluencedDst;
            bool valid = false;

            void clear()
            {
                data.reset();
                sourceVertices = sampleCount = 0;
                bones.clear();
                groups.clear();
                srcVertices.clear();
                dstSlots.clear();
                uninfluencedSrc.clear();
                uninfluencedDst.clear();
                valid = false;
            }
        };
        bool sampleCurrentSkin(osg::NodeVisitor* nv, std::span<const unsigned short> unique, SkinSamples& out,
            SkinSubset* subset = nullptr);
        /// Read the last published skinned positions without allocating an OSG array.
        /// When reading directly from a streamed batch, outLocalToRig carries the
        /// transform from batch output space back to rig-local space so callers can
        /// fold it into their own object-to-world matrix.
        bool readSkinnedPositions(const osg::Vec3f*& outPtr, std::size_t& outCount, osg::Matrixf& outLocalToRig,
            std::vector<osg::Vec3f>& scratch, BatchReadGuard& guard) const;
        const osg::BoundingBox& getTightBoundingBox() const { return mTightBoundingBox; }

        SurfaceDecals* getOrCreateSurfaceDecals();
        const SurfaceDecals* getSurfaceDecals() const { return mSurfaceDecals.get(); }
        SurfaceDecals* getSurfaceDecals() { return mSurfaceDecals.get(); }

        // Instance-only CPU snapshot at the supplied current pose; never reads the previous cull buffer.
        // positionsOnly returns just a fresh vertex array, avoiding material/image copies for per-frame sampling.
        // With referenceOrigin, both boneWorld and the returned positions use world axes relative to that origin.
        // Scene-path translations are rebased in double precision before converting to skinning's float matrices.
        osg::ref_ptr<osg::Geometry> snapshotWorldGeometry(const osg::NodePath& path,
            const std::function<std::optional<osg::Matrixf>(std::string_view)>& boneWorld, bool positionsOnly = false,
            bool dynamicArraysOnly = false, const std::optional<osg::Vec3d>& referenceOrigin = {});

        void accept(osg::NodeVisitor& nv) override;
        bool supports(const osg::PrimitiveFunctor&) const override { return true; }
        void accept(osg::PrimitiveFunctor&) const override;
        osg::BoundingBox computeBoundingBox() const override;

        /// Pre-skin recently visible active RigGeometries in parallel before Cull traversal.
        static void flushParallelSkinning(unsigned int frameNumber);
        /// Discard any queued RigGeometries (e.g. if a frame is aborted before flush).
        static void clearPendingSkinning();
        /// Register (or clear when sceneRoot == nullptr) the scene root where multi-actor
        /// world-space skinned crowd batches attach spatial tile groups.
        static void setWorldSkinRoot(osg::Group* sceneRoot, osg::Node::NodeMask actorMask = 0);
        static osg::Group* getWorldSkinRoot();
        /// Submit any batched dynamic skin drawables for a Skeleton during Cull traversal.
        static void cullDynamicSkinBatch(Skeleton& skeleton, osgUtil::CullVisitor* cv);
        /// Fast-path Cull for a Skeleton whose RigGeometries are batched in DynamicSkinBatch:
        /// skips traversing bone MatrixTransforms when all remaining unbatched drawables (0..4)
        /// have clean, callback-free transform chains. Returns true if Cull was handled.
        static bool tryCullDynamicSkinFastPath(Skeleton& skeleton, osgUtil::CullVisitor* cv);
        /// Fast-path Update for a Skeleton with no UpdateCallbacks inside its bone tree
        /// (e.g. dead ragdolls whose KeyframeControllers were stripped): skips traversing
        /// bone MatrixTransforms and updates batched RigGeometry bounds/skinning queue directly.
        static bool tryUpdateDynamicSkinFastPath(Skeleton& skeleton, osg::NodeVisitor* nv);
        static bool tryComputeDynamicSkinBound(const Skeleton& skeleton, osg::BoundingSphere& outBound);
        /// Release GL objects owned by a Skeleton's dynamic skin batch.
        static void releaseDynamicSkinBatchGLObjects(const DynamicSkinBatch& batch, osg::State* state);

        struct CopyBoundingBoxCallback : osg::Drawable::ComputeBoundingBoxCallback
        {
            osg::BoundingBox boundingBox;

            osg::BoundingBox computeBound(const osg::Drawable&) const override { return boundingBox; }
        };

        struct CopyBoundingSphereCallback : osg::Node::ComputeBoundingSphereCallback
        {
            osg::BoundingSphere boundingSphere;

            osg::BoundingSphere computeBound(const osg::Node&) const override { return boundingSphere; }
        };

    private:
        void cull(osg::NodeVisitor* nv);
        void updateBounds(osg::NodeVisitor* nv);
        void skinForFrame(unsigned int traversalNumber, double* outSkinMs, std::uint32_t* outVertsSkinned,
            bool* outExecuted, bool* outSkippedPose);
        void skinToExternalBuffers(const osg::Matrixf& targetSkinTransform, const osg::Matrixf& targetLocalToOut,
            bool useCofactorNormals, osg::Vec3f* posDst, osg::Vec3f* normDst, osg::Vec4f* tangDst,
            std::size_t expectedVerts, double* outSkinMs, std::uint32_t* outVertsSkinned);
        void buildSkinTransformCache(const osg::NodePath& path);
        bool hasValidSkinTransformCache(const Skeleton& skeleton) const;
        bool refreshBatchEffectiveNodeMask();
        osg::Matrixf evaluateCachedSkinTransform() const;
        osg::Matrixf evaluateRigToSkeletonMatrix() const;
        bool evaluatePositionsInto(const osg::Matrixf& xform, const std::vector<osg::Matrixf>& boneMats,
            std::vector<osg::Vec3f>& out) const;
        bool getLastSkinnedRigLocalPositions(
            const osg::Vec3f*& outPtr, std::size_t& outCount, std::vector<osg::Vec3f>& scratch,
            BatchReadGuard& guard) const;
        std::optional<EvaluatedSkin> evaluateSkin(const osg::Matrixf& xform,
            const std::vector<osg::Matrixf>& boneMats, bool positionsOnly) const;
        std::optional<osg::Matrixf> currentSkinMatrices(osg::NodeVisitor* nv, std::vector<osg::Matrixf>& bones);
        osg::Matrixf skinMatrix(const osg::Matrixf& transform, const std::vector<osg::Matrixf>& bones,
            const BoneWeights& weights) const;
        static std::shared_ptr<DynamicSkinBatch> rebuildSkeletonBatch(
            Skeleton* skel, const std::vector<RigGeometry*>& queuedRigs);
        void queueSkinning();
        static void runSkinTasks(unsigned int frameNumber, bool prof);

        osg::ref_ptr<osg::Geometry> mGeometry[2];
        unsigned int mActiveBuffer{ 0 };
        osg::Geometry* getActiveGeometry() const;

        osg::ref_ptr<osg::Geometry> mSourceGeometry;
        // Copy construction deliberately starts with no instance decals.
        osg::ref_ptr<SurfaceDecals> mSurfaceDecals;
        struct SkinPose
        {
            std::vector<osg::Matrixf> bones;
            osg::Matrixf transform;
            std::array<unsigned int, 3> sourceVersions{};
            bool valid = false;

            bool matches(const SkinPose& previous) const;
        };
        std::unique_ptr<std::array<SkinPose, 2>> mSkinPoses;
        std::vector<osg::Matrixf> mBoneMatScratch;
        osg::ref_ptr<const osg::Vec4Array> mSourceTangents;
        osg::observer_ptr<Skeleton> mSkeleton;

        osg::Matrixf mSkinTransform;
        std::vector<osg::observer_ptr<const osg::Transform>> mCachedSkinChain;
        std::vector<osg::observer_ptr<const osg::Transform>> mRigToSkeletonChain;
        std::vector<osg::observer_ptr<const osg::Node>> mCachedSkinPath;
        std::vector<osg::observer_ptr<const osg::StateSet>> mBatchAncestorStateSets;
        unsigned int mCachedSkinStructureVersion{ 0 };
        std::size_t mCachedSkinSkeletonIndex{ 0 };
        bool mCachedSkinHasSkeletonIndex{ false };
        bool mCachedSkinNested{ false };
        bool mCachedSkinValid{ false };
        bool mBatchHasAncestorCullCallback{ false };
        osg::Node::NodeMask mBatchEffectiveNodeMask{ ~0u };
        osg::Matrixf mBatchLocalToSkeleton;
        bool mBatchLocalToSkeletonIsIdentity{ true };

        struct StreamedView
        {
            unsigned int slot = 0;
            std::uint64_t frameTag = 0;
            std::size_t posByteOffset = 0;
            std::size_t vertCount = 0;
            osg::Matrixf localToOut;
            osg::Matrixf skinTransform;
            bool localToOutIsIdentity = true;
        };
        StreamedView mStreamedView;
        unsigned int mBatchedStreamFrame{ 0 };

        using VertexList = std::vector<unsigned short>;
        struct FlatInfluenceGroup
        {
            std::array<std::uint16_t, 4> bones{};
            std::array<float, 4> weights{};
            std::uint8_t count = 0;
            std::uint32_t vertOffset = 0;
            std::uint32_t vertCount = 0;
        };
        struct InfluenceData
        {
            std::vector<BoneInfo> mBones;
            std::vector<std::pair<BoneWeights, VertexList>> mInfluences;
            // Contiguous flat representation for fast SSE2 skinning (groups with <= 4 bones).
            std::vector<FlatInfluenceGroup> mFlatGroups;
            std::vector<std::uint16_t> mFlatVertices;
            std::vector<std::size_t> mOverflowGroupIndices;
            std::vector<std::uint16_t> mUninfluencedVertices;
            std::size_t mNumVertices = 0;
            std::size_t mMaxVertexIndex = 0;
            bool mHasInfluencedVertices = false;
            osg::Matrixf mTransform;
            std::string mRootBone;

            void rebuildFlatInfluences(std::size_t numVertices = 0);
        };
        std::shared_ptr<InfluenceData> mData;
        std::vector<Bone*> mNodes;
        std::vector<const BonePoseOverride*> mBoneOverrideLookup;
        BonePoseOverrides mBonePoseOverrides; // Owned by this instance; mData remains shared and immutable.
        bool mHasBonePoseOverrides{ false };
        osg::Matrixf getBoneMatrix(std::size_t index) const;

        unsigned int mLastFrameNumber{ 0 };
        unsigned int mLastCullTraversal{ 0 };
        unsigned int mQueuedSkinFrame{ 0 };
        unsigned int mLastSkinnedPoseVersion{ 0 };
        unsigned int mLastBoundsPoseVersion{ 0 };
        bool mBoundsFirstFrame{ true };
        osg::BoundingBox mTightBoundingBox;

        bool initFromParentSkeleton(osg::NodeVisitor* nv);

        osg::Matrixf skinTransform(const osg::NodePath& path, osg::NodePath::const_iterator skeleton) const;
    };

}

#endif
