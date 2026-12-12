#ifndef OPENMW_COMPONENTS_DETOURNAVIGATOR_RECASTMESHOBJECT_H
#define OPENMW_COMPONENTS_DETOURNAVIGATOR_RECASTMESHOBJECT_H

#include "areatype.hpp"
#include "objecttransform.hpp"

#include <components/resource/physicsshape.hpp>

#include <osg/Matrixd>

#include <memory>

namespace DetourNavigator
{
    class CollisionShape
    {
    public:
        CollisionShape(std::shared_ptr<const Resource::PhysicsShapeInstance> instance, const JPH::Shape& shape,
            const ObjectTransform& transform)
            : mInstance(std::move(instance))
            , mShape(shape)
            , mObjectTransform(transform)
        {
        }

        const std::shared_ptr<const Resource::PhysicsShapeInstance>& getInstance() const { return mInstance; }
        const JPH::Shape& getShape() const { return mShape; }
        const ObjectTransform& getObjectTransform() const { return mObjectTransform; }

    private:
        std::shared_ptr<const Resource::PhysicsShapeInstance> mInstance;
        const JPH::Shape& mShape;
        ObjectTransform mObjectTransform;
    };

    class RecastMeshObject
    {
    public:
        enum class Change
        {
            None,
            Transform,
            Geometry,
        };

        RecastMeshObject(const CollisionShape& shape, const osg::Matrixd& transform, AreaType areaType);

        Change update(const osg::Matrixd& transform, AreaType areaType);

        const std::shared_ptr<const Resource::PhysicsShape>& getSource() const { return mSource; }

        const JPH::Shape& getShape() const { return *mShape; }

        const osg::Matrixd& getTransform() const { return mTransform; }

        AreaType getAreaType() const { return mAreaType; }

        const ObjectTransform& getObjectTransform() const { return mObjectTransform; }

    private:
        std::shared_ptr<const Resource::PhysicsShape> mSource;
        ObjectTransform mObjectTransform;
        JPH::ShapeRefC mShape;
        JPH::ShapeRefC mAnimatedShape;
        osg::Matrixd mTransform;
        AreaType mAreaType;
    };
}

#endif
