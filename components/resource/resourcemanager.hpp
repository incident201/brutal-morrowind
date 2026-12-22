#ifndef OPENMW_COMPONENTS_RESOURCE_MANAGER_H
#define OPENMW_COMPONENTS_RESOURCE_MANAGER_H

#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>

#include <osg/Node>
#include <osg/ref_ptr>

#include <components/vfs/pathutil.hpp>

#include "objectcache.hpp"

namespace VFS
{
    class Manager;
}

namespace osg
{
    class Stats;
    class State;
}

namespace Resource
{

    class BaseResourceManager
    {
    public:
        virtual ~BaseResourceManager() = default;
        virtual void updateCache(double referenceTime) = 0;
        virtual void clearCache() = 0;
        virtual void setExpiryDelay(double expiryDelay) = 0;
        virtual void reportStats(unsigned int frameNumber, osg::Stats* stats) const = 0;
        virtual void releaseGLObjects(osg::State* state) = 0;
    };

    /// @brief Base class for managers that require a virtual file system and object cache.
    /// @par This base class implements clearing of the cache, but populating it and what it's used for is up to the
    /// individual sub classes.
    template <class KeyType, class ValueType>
    class GenericResourceManager : public BaseResourceManager
    {
    public:
        typedef GenericObjectCache<KeyType, ValueType> CacheType;

        explicit GenericResourceManager(const VFS::Manager* vfs, double expiryDelay)
            : mVFS(vfs)
            , mCache(std::make_unique<CacheType>())
            , mExpiryDelay(expiryDelay)
        {
        }

        virtual ~GenericResourceManager() = default;

        /// Clear cache entries that have not been referenced for longer than expiryDelay.
        void updateCache(double referenceTime) override { mCache->update(referenceTime, mExpiryDelay); }

        /// Clear all cache entries.
        void clearCache() override { mCache->clear(); }

        /// How long to keep objects in cache after no longer being referenced.
        void setExpiryDelay(double expiryDelay) final { mExpiryDelay = expiryDelay; }
        double getExpiryDelay() const { return mExpiryDelay; }

        const VFS::Manager* getVFS() const { return mVFS; }

        void reportStats(unsigned int frameNumber, osg::Stats* stats) const override {}

        void releaseGLObjects(osg::State* state) override
        {
            // Only meaningful for caches whose values are GL-backed; see objectcache.hpp.
            if constexpr (requires { mCache->releaseGLObjects(state); })
                mCache->releaseGLObjects(state);
        }

    protected:
        const VFS::Manager* mVFS;
        std::unique_ptr<CacheType> mCache;
        double mExpiryDelay;
    };

    /// Caching a scene graph is the common case, so it gets a name rather than the
    /// same template arguments at every use.
    template <class KeyType>
    using NodeResourceManager = GenericResourceManager<KeyType, osg::ref_ptr<osg::Node>>;

    template <class ValueType>
    class ResourceManager : public GenericResourceManager<std::string, ValueType>
    {
    public:
        explicit ResourceManager(const VFS::Manager* vfs, double expiryDelay)
            : GenericResourceManager<std::string, ValueType>(vfs, expiryDelay)
        {
        }

    protected:
        using GenericResourceManager<std::string, ValueType>::mCache;
        using GenericResourceManager<std::string, ValueType>::mVFS;

        /// Deduplicates concurrent loads of the same VFS key across threads.
        /// Precondition: loaders on a given ResourceManager must not form cross-key cycles
        /// (e.g. thread 1 loading A->B while thread 2 loads B->A) or they will deadlock.
        template <class Loader>
        ValueType getOrLoad(VFS::Path::NormalizedView key, Loader&& loader)
        {
            for (;;)
            {
                if (ValueType cached = mCache->getRefFromObjectCache(key))
                    return cached;

                std::shared_ptr<InFlightEntry> entry;
                bool isOwner = false;
                {
                    std::unique_lock<std::mutex> lock(mInFlightMutex);
                    if (ValueType cached = mCache->getRefFromObjectCache(key))
                        return cached;

                    auto it = mInFlight.find(key.value());
                    if (it != mInFlight.end())
                    {
                        entry = it->second;
                        if (entry->mOwner == std::this_thread::get_id())
                        {
                            lock.unlock();
                            ValueType value = loader();
                            mCache->addEntryToObjectCache(key.value(), value);
                            return value;
                        }
                    }
                    else
                    {
                        entry = std::make_shared<InFlightEntry>();
                        entry->mOwner = std::this_thread::get_id();
                        mInFlight.emplace(std::string(key.value()), entry);
                        isOwner = true;
                    }
                }

                if (!isOwner)
                {
                    std::unique_lock<std::mutex> lock(mInFlightMutex);
                    entry->mCv.wait(lock, [&entry] { return entry->mDone; });
                    if (entry->mSucceeded)
                        return entry->mValue;
                    continue;
                }

                bool completed = false;
                struct Cleanup
                {
                    ResourceManager& mSelf;
                    std::string_view mKey;
                    std::shared_ptr<InFlightEntry>& mEntry;
                    bool& mCompleted;
                    ~Cleanup()
                    {
                        if (!mCompleted)
                        {
                            std::lock_guard<std::mutex> lock(mSelf.mInFlightMutex);
                            mEntry->mDone = true;
                            mEntry->mSucceeded = false;
                            if (auto it = mSelf.mInFlight.find(mKey);
                                it != mSelf.mInFlight.end() && it->second == mEntry)
                                mSelf.mInFlight.erase(it);
                            mEntry->mCv.notify_all();
                        }
                    }
                } cleanup{ *this, key.value(), entry, completed };

                ValueType value = loader();
                mCache->addEntryToObjectCache(key.value(), value);

                {
                    std::lock_guard<std::mutex> lock(mInFlightMutex);
                    entry->mValue = value;
                    entry->mDone = true;
                    entry->mSucceeded = true;
                    if (auto it = mInFlight.find(key.value()); it != mInFlight.end() && it->second == entry)
                        mInFlight.erase(it);
                    completed = true;
                    entry->mCv.notify_all();
                }
                return value;
            }
        }

    private:
        struct InFlightEntry
        {
            std::condition_variable mCv;
            std::thread::id mOwner;
            ValueType mValue{};
            bool mDone = false;
            bool mSucceeded = false;
        };

        struct TransparentStringHash
        {
            using is_transparent = void;
            std::size_t operator()(std::string_view sv) const noexcept { return std::hash<std::string_view>{}(sv); }
            std::size_t operator()(const std::string& s) const noexcept { return std::hash<std::string_view>{}(s); }
        };

        std::mutex mInFlightMutex;
        std::unordered_map<std::string, std::shared_ptr<InFlightEntry>, TransparentStringHash, std::equal_to<>>
            mInFlight;
    };

}

#endif
