#ifndef OPENMW_COMPONENTS_PHYSICSSHAPEMANAGER_H
#define OPENMW_COMPONENTS_PHYSICSSHAPEMANAGER_H

#include <memory>

#include <osg/ref_ptr>

#include <components/vfs/pathutil.hpp>

#include "physicsshape.hpp"
#include "multiobjectcache.hpp"
#include "resourcemanager.hpp"

namespace Resource
{
    class SceneManager;
    class NifFileManager;

    struct PhysicsShape;
    class PhysicsShapeInstance;

    /// Handles loading, caching and "instancing" of physics shapes.
    /// A shape 'instance' is a clone of another shape, with the goal of setting a different scale on this instance.
    /// @note May be used from any thread.
    class PhysicsShapeManager : public ResourceManager<std::shared_ptr<const PhysicsShape>>
    {
    public:
        PhysicsShapeManager(
            const VFS::Manager* vfs, SceneManager* sceneMgr, NifFileManager* nifFileManager, double expiryDelay);
        ~PhysicsShapeManager();

        /// @note May return a null pointer if the object has no shape.
        std::shared_ptr<const PhysicsShape> getShape(VFS::Path::NormalizedView name);

        /// Create an instance of the given shape and cache it for later use, so that future calls to getInstance() can
        /// simply return the cached instance instead of having to create a new one.
        /// @note The returned shared_ptr may be kept by the caller to ensure that the instance stays in cache for as
        /// long as needed.
        std::shared_ptr<PhysicsShapeInstance> cacheInstance(VFS::Path::NormalizedView name);

        /// @note May return a null pointer if the object has no shape.
        std::shared_ptr<PhysicsShapeInstance> getInstance(VFS::Path::NormalizedView name);

        /// @see ResourceManager::updateCache
        void updateCache(double referenceTime) override;

        void clearCache() override;

        void reportStats(unsigned int frameNumber, osg::Stats* stats) const override;

    private:
        std::shared_ptr<PhysicsShapeInstance> createInstance(VFS::Path::NormalizedView name);

        std::unique_ptr<MultiObjectCache<std::shared_ptr<PhysicsShapeInstance>>> mInstanceCache;
        SceneManager* mSceneManager;
        NifFileManager* mNifFileManager;
    };

}

#endif
