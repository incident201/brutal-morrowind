#include <components/nif/controller.hpp>
#include <components/nif/data.hpp>
#include <components/nifosg/controller.hpp>
#include <components/sceneutil/morphgeometry.hpp>
#include <gtest/gtest.h>
#include <memory>
#include <osg/FrameStamp>
#include <osg/Geometry>
#include <osg/StateSet>

TEST(NifOsgUVControllerTest, updatesEveryTextureUnit)
{
    Nif::NiUVData data;
    data.mKeyList[0] = std::make_shared<Nif::FloatKeyMap>();
    data.mKeyList[0]->mKeys = { { 0.f, { 0.5f, 0.f, 0.f } } };
    osg::ref_ptr<NifOsg::UVController> controller = new NifOsg::UVController(&data, { 0, 3, 7 });
    controller->setSource(std::make_shared<SceneUtil::FrameTimeSource>());
    osg::ref_ptr<osg::StateSet> stateset = new osg::StateSet;
    controller->setDefaults(stateset);
    osg::NodeVisitor visitor;
    visitor.setFrameStamp(new osg::FrameStamp);
    controller->apply(stateset, &visitor);
    for (const char* name : { "texMat0", "texMat3", "texMat7" })
    {
        osg::Matrixf matrix;
        ASSERT_TRUE(stateset->getUniform(name)->get(matrix)) << name;
        EXPECT_EQ(matrix, osg::Matrixf::translate(-0.5f, 0.f, 0.f)) << name;
    }
}

TEST(NifOsgVisControllerTest, calculateHandlesNullData)
{
    Nif::NiVisController ctrl;
    ctrl.mInterpolator = nullptr;
    ctrl.mData = nullptr;
    NifOsg::VisController vis(&ctrl, 0);
    EXPECT_TRUE(vis.calculate(0.f));

    // Constant NiBoolInterpolator (no key data) falls through to null mData in calculate()
    Nif::NiBoolInterpolator boolInterp;
    boolInterp.mRecordType = Nif::RC_NiBoolInterpolator;
    boolInterp.mDefaultValue = 0;
    boolInterp.mData = nullptr;
    Nif::NiVisController constCtrl;
    constCtrl.mInterpolator = Nif::NiInterpolatorPtr(&boolInterp);
    constCtrl.mData = nullptr;
    NifOsg::VisController constVis(&constCtrl, 0);
    EXPECT_TRUE(constVis.calculate(0.f));
}

TEST(NifOsgGeomMorpherControllerTest, clampsInterpolatorsToMorphTargetCount)
{
    Nif::NiFloatData floatData;
    floatData.mKeyList = std::make_shared<Nif::FloatKeyMap>();
    floatData.mKeyList->mKeys = { { 0.f, { 0.5f, 0.f, 0.f } } };

    Nif::NiFloatInterpolator interp;
    interp.mRecordType = Nif::RC_NiFloatInterpolator;
    interp.mDefaultValue = 0.5f;
    interp.mData = Nif::NiFloatDataPtr(&floatData);

    Nif::NiGeomMorpherController ctrl;
    ctrl.mData = nullptr;
    ctrl.mInterpolators.resize(4);
    for (auto& slot : ctrl.mInterpolators)
        slot = Nif::NiInterpolatorPtr(&interp);
    ctrl.mWeights = { 1.f, 1.f, 1.f, 1.f };

    osg::ref_ptr<NifOsg::GeomMorpherController> controller = new NifOsg::GeomMorpherController(&ctrl);
    controller->setSource(std::make_shared<SceneUtil::FrameTimeSource>());

    osg::ref_ptr<osg::Geometry> base = new osg::Geometry;
    osg::ref_ptr<osg::Vec3Array> verts = new osg::Vec3Array;
    verts->push_back(osg::Vec3f(0.f, 0.f, 0.f));
    base->setVertexArray(verts);
    osg::ref_ptr<SceneUtil::MorphGeometry> morph = new SceneUtil::MorphGeometry;
    morph->setSourceGeometry(base);
    osg::ref_ptr<osg::Vec3Array> t0 = new osg::Vec3Array;
    t0->push_back(osg::Vec3f(0.f, 0.f, 0.f));
    osg::ref_ptr<osg::Vec3Array> t1 = new osg::Vec3Array;
    t1->push_back(osg::Vec3f(1.f, 0.f, 0.f));
    morph->addMorphTarget(t0, 0.f);
    morph->addMorphTarget(t1, 0.f);

    osg::NodeVisitor visitor;
    visitor.setFrameStamp(new osg::FrameStamp);
    EXPECT_NO_THROW((*controller)(morph.get(), &visitor));
    EXPECT_FLOAT_EQ(morph->getMorphTarget(1).getWeight(), 0.5f);
}
