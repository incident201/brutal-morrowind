#ifndef OPENMW_SCENEUTIL_BATCHMATERIAL_H
#define OPENMW_SCENEUTIL_BATCHMATERIAL_H

#include <array>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include <osg/BoundingBox>
#include <osg/Matrixd>
#include <osg/StateSet>
#include <osg/Texture>
#include <osg/Uniform>

namespace SceneUtil
{
    constexpr std::size_t BatchTextureUnits = 8;
    using BatchTextures = std::array<osg::ref_ptr<const osg::Texture>, BatchTextureUnits>;

    struct MaterialUniformSet
    {
        std::vector<osg::ref_ptr<const osg::Uniform>> uniforms;
    };

    /// Interns an immutable osg::Uniform (no update/event callbacks) by (name, type, count, value bytes)
    /// so identical uniforms across StateSets share a single pointer and avoid redundant glUniform* calls.
    osg::ref_ptr<const osg::Uniform> internImmutableUniform(const osg::Uniform* src);

    namespace BatchStateUtil
    {
        double matrixDet3x3(const osg::Matrixd& m);
        bool canBakeFrontFace(const osg::StateSet* ss, const std::vector<const osg::StateSet*>& stack,
            bool& outClockwise);
        bool hasDynamicCallbacks(const osg::StateSet* ss);
        bool isEligibleForMultiDrawBatch(const osg::StateSet* ss);
        std::string buildPartitionKey(const osg::StateSet* ss, bool hasNormals, bool hasTangents, bool hasColors,
            std::uint8_t uvMask, std::uint32_t extraTag = 0);
        std::string buildSubBatchKey(const osg::StateSet* ss);
        struct PartitionStateResult
        {
            osg::ref_ptr<osg::StateSet> partitionStateSet;
            std::vector<std::string> varyingUniformNames;
            std::vector<osg::ref_ptr<const osg::Uniform>> baseUniforms;
            std::array<unsigned int, BatchTextureUnits> samplerNameIDs{};
            std::uint8_t usedTexUnitMask = 0;
            bool hasAlphaTest = false;
        };

        PartitionStateResult buildPartitionStateSet(
            const osg::StateSet* sampleStateSet, const std::vector<const osg::StateSet*>& subGroupStateSets);

        class MaterialTable
        {
        public:
            MaterialTable(const PartitionStateResult& partition, std::vector<MaterialUniformSet>& materials)
                : mPartition(partition)
                , mMaterials(materials)
            {
            }

            std::uint32_t prepare(const osg::StateSet& state, BatchTextures& textures, std::uint8_t& mask);

        private:
            const PartitionStateResult& mPartition;
            std::vector<MaterialUniformSet>& mMaterials;
            std::unordered_map<std::string, std::uint32_t> mIndices;
        };

        struct LocalFrustum
        {
            osg::Vec4f planes[5];
            int count = 4;
        };

        LocalFrustum extractLocalFrustum(const osg::Matrixd& mv, const osg::Matrixd& proj);
        bool intersectsFrustum(const osg::BoundingBoxf& bb, const LocalFrustum& frustum);
        osg::BoundingBoxf transformBoundingBox(const osg::BoundingBoxf& localBox, const osg::Matrixd& mat);
    }
}

#endif
