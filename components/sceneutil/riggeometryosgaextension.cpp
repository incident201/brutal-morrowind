#include "riggeometryosgaextension.hpp"

#include <osgAnimation/RigGeometry>

#include <osg/Drawable>
#include <osg/NodeVisitor>
#include <osg/TriangleIndexFunctor>

#include <osgUtil/CullVisitor>

#include <components/debug/debuglog.hpp>
#include <components/misc/strings/algorithm.hpp>
#include <components/resource/scenemanager.hpp>

#include <algorithm>

namespace SceneUtil
{

    OsgaRigGeometry::OsgaRigGeometry()
        : osgAnimation::RigGeometry()
    {
        setDataVariance(osg::Object::STATIC);
    }

    OsgaRigGeometry::OsgaRigGeometry(const osgAnimation::RigGeometry& copy, const osg::CopyOp& copyop)
        : osgAnimation::RigGeometry(copy, copyop)
    {
        setDataVariance(osg::Object::STATIC);
    }

    OsgaRigGeometry::OsgaRigGeometry(const OsgaRigGeometry& copy, const osg::CopyOp& copyop)
        : osgAnimation::RigGeometry(copy, copyop)
    {
        setDataVariance(osg::Object::STATIC);
    }

    void OsgaRigGeometry::computeMatrixFromRootSkeleton(osg::MatrixList mtxList)
    {
        if (!_root.valid())
        {
            Log(Debug::Warning) << "Warning " << className()
                                << "::computeMatrixFromRootSkeleton if you have this message it means you miss to call "
                                   "buildTransformer(Skeleton* root), or your RigGeometry ("
                                << getName() << ") is not attached to a Skeleton subgraph";
            return;
        }
        if (mtxList.empty())
            return;
        osg::Matrix notRoot = _root->getMatrix();
        _matrixFromSkeletonToGeometry = mtxList[0] * osg::Matrix::inverse(notRoot);
        _invMatrixFromSkeletonToGeometry = osg::Matrix::inverse(_matrixFromSkeletonToGeometry);
        _needToComputeMatrix = false;
    }

    RigGeometryHolder::RigGeometryHolder()
        : mBackToOrigin(nullptr)
        , mLastFrameNumber(0)
        , mIsBodyPart(false)
    {
    }

    RigGeometryHolder::RigGeometryHolder(const RigGeometryHolder& copy, const osg::CopyOp& copyop)
        : Drawable(copy, copyop)
        , mBackToOrigin(copy.mBackToOrigin)
        , mLastFrameNumber(0)
        , mIsBodyPart(copy.mIsBodyPart)
    {
        setUseVertexBufferObjects(true);

        if (!copy.getSourceRigGeometry())
        {
            Log(Debug::Error) << "copy constructor of RigGeometryHolder partially failed (no source RigGeometry)";
            return;
        }

        osg::ref_ptr<OsgaRigGeometry> rigGeometry = new OsgaRigGeometry(*copy.getSourceRigGeometry(), copyop);
        setSourceRigGeometry(std::move(rigGeometry));
    }

    RigGeometryHolder::RigGeometryHolder(const osgAnimation::RigGeometry& copy, const osg::CopyOp& copyop)
        : mBackToOrigin(nullptr)
        , mLastFrameNumber(0)
        , mIsBodyPart(false)
    {
        setUseVertexBufferObjects(true);

        osg::ref_ptr<OsgaRigGeometry> rigGeometry = new OsgaRigGeometry(copy, copyop);
        setSourceRigGeometry(std::move(rigGeometry));
    }

    void RigGeometryHolder::setSourceRigGeometry(osg::ref_ptr<OsgaRigGeometry> sourceRigGeometry)
    {
        for (unsigned int i = 0; i < 2; ++i)
            mGeometry.at(i) = nullptr;

        mSourceRigGeometry = sourceRigGeometry;

        _boundingBox = mSourceRigGeometry->getComputeBoundingBoxCallback()->computeBound(*mSourceRigGeometry);
        _boundingSphere = osg::BoundingSphere(_boundingBox);

        for (unsigned int i = 0; i < 2; ++i)
        {
            const OsgaRigGeometry& from = *sourceRigGeometry;

            // DO NOT COPY AND PASTE THIS CODE. Cloning osg::Geometry without also cloning its contained Arrays is
            // generally unsafe. In this specific case the operation is safe under the following two assumptions:
            // - When Arrays are removed or replaced in the cloned geometry, the original Arrays in their place must
            // outlive the cloned geometry regardless. (ensured by mSourceRigGeometry, possibly also
            // RigGeometry._geometry)
            // - Arrays that we add or replace in the cloned geometry must be explicitely forbidden from reusing
            // BufferObjects of the original geometry.
            mGeometry.at(i) = new OsgaRigGeometry(from, osg::CopyOp::SHALLOW_COPY);
            mGeometry.at(i)->getOrCreateUserDataContainer()->addUserObject(mSourceRigGeometry.get());

            OsgaRigGeometry& to = *mGeometry.at(i);
            to.setSupportsDisplayList(false);
            to.setUseVertexBufferObjects(true);
            to.setCullingActive(false); // make sure to disable culling since that's handled by this class

            to.setDataVariance(osg::Object::STATIC);
            to.setNeedToComputeMatrix(true);

            // vertices and normals are modified every frame, so we need to deep copy them.
            // assign a dedicated VBO to make sure that modifications don't interfere with source geometry's VBO.
            osg::ref_ptr<osg::VertexBufferObject> vbo(new osg::VertexBufferObject);
            vbo->setUsage(GL_DYNAMIC_DRAW_ARB);

            if (const osg::Array* vertices = from.getVertexArray())
            {
                osg::ref_ptr<osg::Array> vertexArray
                    = static_cast<osg::Array*>(vertices->clone(osg::CopyOp::DEEP_COPY_ALL));
                if (vertexArray)
                {
                    vertexArray->setVertexBufferObject(vbo);
                    to.setVertexArray(vertexArray);
                }
            }

            if (const osg::Array* normals = from.getNormalArray())
            {
                osg::ref_ptr<osg::Array> normalArray
                    = static_cast<osg::Array*>(normals->clone(osg::CopyOp::DEEP_COPY_ALL));
                if (normalArray)
                {
                    normalArray->setVertexBufferObject(vbo);
                    to.setNormalArray(normalArray, osg::Array::BIND_PER_VERTEX);
                }
            }

            if (const osg::Vec4Array* tangents = dynamic_cast<const osg::Vec4Array*>(from.getTexCoordArray(7)))
            {
                osg::ref_ptr<osg::Array> tangentArray
                    = static_cast<osg::Array*>(tangents->clone(osg::CopyOp::DEEP_COPY_ALL));
                if (tangentArray)
                {
                    tangentArray->setVertexBufferObject(vbo);
                    to.setTexCoordArray(7, tangentArray, osg::Array::BIND_PER_VERTEX);
                }
            }
        }
    }

    osg::ref_ptr<OsgaRigGeometry> RigGeometryHolder::getSourceRigGeometry() const
    {
        return mSourceRigGeometry;
    }

    std::vector<std::string> RigGeometryHolder::getInfluencingBoneNames() const
    {
        std::vector<std::string> names;
        if (mSourceRigGeometry && mSourceRigGeometry->getInfluenceMap())
            for (const auto& [name, weights] : *mSourceRigGeometry->getInfluenceMap())
                names.push_back(name);
        return names;
    }

    void RigGeometryHolder::retainTrianglesOfBones(const std::vector<std::string>& bones)
    {
        if (!mSourceRigGeometry || !mSourceRigGeometry->getInfluenceMap() || !mSourceRigGeometry->getVertexArray())
            return;
        const auto& source = *mSourceRigGeometry;
        const auto& influences = *source.getInfluenceMap();
        const auto isRetained = [&](const std::string& name) {
            return std::any_of(bones.begin(), bones.end(),
                [&](const std::string& bone) { return Misc::StringUtils::ciEqual(name, bone); });
        };
        const auto count = source.getVertexArray()->getNumElements();
        std::vector<float> total(count, 0.f), retained(count, 0.f);
        for (const auto& [name, weights] : influences)
        {
            const bool keep = isRetained(name);
            for (const auto& [vertex, weight] : weights)
                if (vertex < count)
                {
                    total[vertex] += weight;
                    if (keep)
                        retained[vertex] += weight;
                }
        }
        std::vector<bool> owned(count, false);
        for (unsigned int vertex = 0; vertex < count; ++vertex)
            owned[vertex] = retained[vertex] > total[vertex] * .5f && retained[vertex] > 0.f;

        osg::ref_ptr<osgAnimation::VertexInfluenceMap> fitted = new osgAnimation::VertexInfluenceMap;
        for (const auto& [name, weights] : influences)
        {
            const bool keep = isRetained(name);
            osgAnimation::VertexInfluence kept;
            kept.setName(weights.getName());
            for (const auto& [vertex, weight] : weights)
                if (vertex < count)
                {
                    // OSG skins the entire array, including vertices outside the
                    // retained topology. Preserve their original weights to avoid
                    // introducing empty vertex groups and per-frame warnings.
                    if (!owned[vertex])
                        kept.emplace_back(vertex, weight);
                    else if (keep && weight > 0.f)
                        kept.emplace_back(vertex, weight / retained[vertex]);
                }
            if (!kept.empty())
                fitted->emplace(name, std::move(kept));
        }
        bool changed = *fitted != influences;
        for (unsigned int set = 0; !changed && set < source.getNumPrimitiveSets(); ++set)
        {
            const auto* primitives = source.getPrimitiveSet(set);
            if (!primitives)
                continue;
            for (unsigned int i = 0; i < primitives->getNumIndices(); ++i)
            {
                const auto vertex = primitives->index(i);
                if (vertex >= count || !owned[vertex])
                {
                    changed = true;
                    break;
                }
            }
        }
        if (!changed)
            return;

        struct ArmTriangles
        {
            const std::vector<bool>* vertices;
            osg::DrawElementsUInt* indices;
            void operator()(unsigned int a, unsigned int b, unsigned int c)
            {
                if (a < vertices->size() && b < vertices->size() && c < vertices->size()
                    && (*vertices)[a] && (*vertices)[b] && (*vertices)[c])
                {
                    indices->push_back(a);
                    indices->push_back(b);
                    indices->push_back(c);
                }
            }
        };
        osg::ref_ptr<osg::DrawElementsUInt> indices = new osg::DrawElementsUInt(GL_TRIANGLES);
        osg::TriangleIndexFunctor<ArmTriangles> triangles;
        triangles.vertices = &owned;
        triangles.indices = indices;
        source.accept(triangles);
        osg::ref_ptr<OsgaRigGeometry> geometry = new OsgaRigGeometry(source, osg::CopyOp::SHALLOW_COPY);
        geometry->setInfluenceMap(fitted);
        geometry->removePrimitiveSet(0, geometry->getNumPrimitiveSets());
        if (!indices->empty())
            geometry->addPrimitiveSet(indices);
        // OSG's skinning implementation can copy topology from the bind source
        // while preparing the rig. Detach that source as well as the influence map.
        if (const auto* bind = source.getSourceGeometry())
        {
            osg::ref_ptr<osg::Geometry> bindGeometry = new osg::Geometry(*bind, osg::CopyOp::SHALLOW_COPY);
            bindGeometry->setPrimitiveSetList(geometry->getPrimitiveSetList());
            geometry->setSourceGeometry(bindGeometry);
        }
        setSourceRigGeometry(std::move(geometry));
        mLastFrameNumber = ~0u;
    }

    void RigGeometryHolder::updateRigGeometry(OsgaRigGeometry* geom, osg::NodeVisitor* nv)
    {
        if (!geom)
            return;

        if (!geom->getSkeleton() && !this->getParents().empty())
        {
            osgAnimation::RigGeometry::FindNearestParentSkeleton finder;
            if (this->getParents().size() > 1)
                Log(Debug::Warning) << "A RigGeometry should not have multi parent ( " << geom->getName() << " )";
            this->getParents()[0]->accept(finder);

            if (!finder._root.valid())
            {
                Log(Debug::Warning) << "A RigGeometry did not find a parent skeleton for RigGeometry ( "
                                    << geom->getName() << " )";
                return;
            }
            geom->getRigTransformImplementation()->prepareData(*geom);
            geom->setSkeleton(finder._root.get());
        }

        if (!geom->getSkeleton())
            return;

        if (geom->getNeedToComputeMatrix())
        {
            osgAnimation::Skeleton* root = geom->getSkeleton();
            if (!root)
            {
                Log(Debug::Warning)
                    << "Warning: if you have this message it means you miss to call buildTransformer(Skeleton* root), "
                       "or your RigGeometry is not attached to a Skeleton subgraph";
                return;
            }
            osg::MatrixList mtxList
                = root->getWorldMatrices(root); // We always assume that RigGeometries have origin at their root
            geom->computeMatrixFromRootSkeleton(std::move(mtxList));

            if (mIsBodyPart && mBackToOrigin)
                updateBackToOriginTransform(geom);
        }

        if (geom->getSourceGeometry())
        {
            osg::Drawable::UpdateCallback* up
                = dynamic_cast<osg::Drawable::UpdateCallback*>(geom->getSourceGeometry()->getUpdateCallback());
            if (up)
            {
                up->update(nv, geom->getSourceGeometry());
            }
        }

        geom->update();
    }

    OsgaRigGeometry* RigGeometryHolder::getGeometry(int geometry)
    {
        return mGeometry.at(geometry).get();
    }

    void RigGeometryHolder::updateBackToOriginTransform(OsgaRigGeometry* geometry)
    {
        osgAnimation::Skeleton* skeleton = geometry->getSkeleton();
        if (skeleton && mBackToOrigin && mBackToOrigin->getNumParents() > 0)
        {
            osg::MatrixList mtxList = mBackToOrigin->getParent(0)->getWorldMatrices(skeleton);
            if (mtxList.empty())
                return;
            osg::Matrix skeletonMatrix = skeleton->getMatrix();
            osg::Matrixf matrixFromSkeletonToGeometry = mtxList[0] * osg::Matrix::inverse(skeletonMatrix);
            osg::Matrixf invMatrixFromSkeletonToGeometry = osg::Matrix::inverse(matrixFromSkeletonToGeometry);
            mBackToOrigin->setMatrix(invMatrixFromSkeletonToGeometry);
        }
    }

    void RigGeometryHolder::accept(osg::NodeVisitor& nv)
    {
        if (!nv.validNodeMask(*this))
            return;

        nv.pushOntoNodePath(this);

        if (nv.getVisitorType() == osg::NodeVisitor::CULL_VISITOR && mSourceRigGeometry.get())
        {
            // The cull visitor won't be applied to the node itself,
            // but we want to use its state to render the child geometry.
            osg::StateSet* stateset = getStateSet();
            osgUtil::CullVisitor* cv = static_cast<osgUtil::CullVisitor*>(&nv);
            if (stateset)
                cv->pushStateSet(stateset);

            unsigned int traversalNumber = nv.getTraversalNumber();
            if (mLastFrameNumber == traversalNumber)
            {
                OsgaRigGeometry& geom = *getRigGeometryPerFrame(mLastFrameNumber);

                nv.pushOntoNodePath(&geom);
                nv.apply(geom);
                nv.popFromNodePath();
            }
            else
            {
                mLastFrameNumber = traversalNumber;

                OsgaRigGeometry& geom = *getRigGeometryPerFrame(mLastFrameNumber);

                if (mIsBodyPart)
                {
                    if (mBackToOrigin)
                        updateBackToOriginTransform(&geom);
                    else if (getNumParents() > 0)
                    {
                        osg::MatrixTransform* matrixTransform
                            = dynamic_cast<osg::MatrixTransform*>(getParent(0));
                        if (matrixTransform)
                        {
                            mBackToOrigin = matrixTransform;
                            updateBackToOriginTransform(&geom);
                        }
                    }
                }

                updateRigGeometry(&geom, &nv);

                nv.pushOntoNodePath(&geom);
                nv.apply(geom);
                nv.popFromNodePath();
            }

            if (stateset)
                cv->popStateSet();
        }
        else if (nv.getVisitorType() == osg::NodeVisitor::UPDATE_VISITOR)
        {
        }
        else
            nv.apply(*this);

        nv.popFromNodePath();
    }

    void RigGeometryHolder::accept(osg::PrimitiveFunctor& func) const
    {
        if (OsgaRigGeometry* geom = getRigGeometryPerFrame(mLastFrameNumber))
            geom->accept(func);
    }

    OsgaRigGeometry* RigGeometryHolder::getRigGeometryPerFrame(unsigned int frame) const
    {
        return mGeometry.at(frame % 2).get();
    }

}
