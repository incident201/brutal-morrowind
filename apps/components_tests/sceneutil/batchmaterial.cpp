#include <components/sceneutil/batchmaterial.hpp>

#include <gtest/gtest.h>
#include <osg/Image>
#include <osg/StateSet>
#include <osg/Texture2D>

namespace
{
    osg::ref_ptr<osg::Texture2D> makeNamedTexture(const std::string& filename)
    {
        osg::ref_ptr<osg::Image> img = new osg::Image;
        img->setFileName(filename);
        osg::ref_ptr<osg::Texture2D> tex = new osg::Texture2D;
        tex->setImage(img);
        return tex;
    }

    TEST(BatchMaterialTest, DefaultOffAndExplicitOnTextureAttributesSharePartitionAndSubBatch)
    {
        auto texA = makeNamedTexture("textures/tx_stone_01.dds");
        auto texB = makeNamedTexture("textures/tx_wood_01.dds");

        osg::ref_ptr<osg::StateSet> ssDefault = new osg::StateSet;
        ssDefault->setTextureAttribute(0, texA); // OSG default OverrideValue == OFF (0), still active!

        osg::ref_ptr<osg::StateSet> ssExplicitOn = new osg::StateSet;
        ssExplicitOn->setTextureAttribute(0, texB, osg::StateAttribute::ON);

        const std::string pDefault = SceneUtil::BatchStateUtil::buildPartitionKey(ssDefault, true, false, false, 1);
        const std::string pOn = SceneUtil::BatchStateUtil::buildPartitionKey(ssExplicitOn, true, false, false, 1);
        EXPECT_EQ(pDefault, pOn);

        auto partState = SceneUtil::BatchStateUtil::buildPartitionStateSet(ssDefault, { ssDefault, ssExplicitOn });
        EXPECT_EQ(partState.usedTexUnitMask, 1u);

        std::vector<SceneUtil::MaterialUniformSet> materials;
        SceneUtil::BatchStateUtil::MaterialTable table(partState, materials);

        SceneUtil::BatchTextures boundDefault{};
        std::uint8_t maskDefault = 0;
        table.prepare(*ssDefault, boundDefault, maskDefault);
        EXPECT_EQ(maskDefault, 1u);
        EXPECT_EQ(boundDefault[0].get(), texA.get());

        SceneUtil::BatchTextures boundOn{};
        std::uint8_t maskOn = 0;
        table.prepare(*ssExplicitOn, boundOn, maskOn);
        EXPECT_EQ(maskOn, 1u);
        EXPECT_EQ(boundOn[0].get(), texB.get());
    }

    TEST(BatchMaterialTest, NamedTextureKeyMergesIdenticalFilesAndSplitsModifiedOrParamDiffs)
    {
        auto tex1 = makeNamedTexture("textures/tx_stone_01.dds");
        auto tex2 = makeNamedTexture("textures/tx_stone_01.dds");
        auto texDiffBorder = makeNamedTexture("textures/tx_stone_01.dds");
        texDiffBorder->setBorderColor(osg::Vec4d(1.0, 0.0, 0.0, 1.0));
        auto texModified = makeNamedTexture("textures/tx_stone_01.dds");
        texModified->getImage()->dirty();

        osg::ref_ptr<osg::StateSet> ss1 = new osg::StateSet;
        ss1->setTextureAttribute(0, tex1);
        osg::ref_ptr<osg::StateSet> ss2 = new osg::StateSet;
        ss2->setTextureAttribute(0, tex2, osg::StateAttribute::ON);
        osg::ref_ptr<osg::StateSet> ssBorder = new osg::StateSet;
        ssBorder->setTextureAttribute(0, texDiffBorder);
        osg::ref_ptr<osg::StateSet> ssModified = new osg::StateSet;
        ssModified->setTextureAttribute(0, texModified);

        const std::string k1 = SceneUtil::BatchStateUtil::buildSubBatchKey(ss1);
        const std::string k2 = SceneUtil::BatchStateUtil::buildSubBatchKey(ss2);
        const std::string kBorder = SceneUtil::BatchStateUtil::buildSubBatchKey(ssBorder);
        const std::string kModified = SceneUtil::BatchStateUtil::buildSubBatchKey(ssModified);

        EXPECT_EQ(k1, k2);
        EXPECT_NE(k1, kBorder);
        EXPECT_NE(k1, kModified);
    }
}
