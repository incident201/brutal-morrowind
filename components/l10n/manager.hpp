#ifndef COMPONENTS_L10N_MANAGER_H
#define COMPONENTS_L10N_MANAGER_H

#include <memory>
#include <mutex>

#include <components/l10n/messagebundles.hpp>

namespace VFS
{
    class Manager;
}

namespace L10n
{

    class Manager
    {
    public:
        Manager(const VFS::Manager* vfs)
            : mVFS(vfs)
        {
        }

        void dropCache()
        {
            std::lock_guard<std::mutex> lock(mMutex);
            mCache.clear();
        }
        void setPreferredLocales(const std::vector<std::string>& locales, bool gmstHasPriority = true);
        std::vector<icu::Locale> getPreferredLocales() const
        {
            std::lock_guard<std::mutex> lock(mMutex);
            return mPreferredLocales;
        }
        void setGmstLoader(GmstLoader fn)
        {
            std::lock_guard<std::mutex> lock(mMutex);
            mGmstLoader = std::move(fn);
        }

        std::shared_ptr<const MessageBundles> getContext(
            std::string_view contextName, const std::string& fallbackLocale = "en");

        std::string getMessage(std::string_view contextName, std::string_view key)
        {
            return getContext(contextName)->formatMessage(key, {}, {});
        }

    private:
        void readLangData(std::string_view name, MessageBundles& ctx, const icu::Locale& lang);
        void updateContext(std::string_view name, MessageBundles& ctx);

        const VFS::Manager* mVFS;
        mutable std::mutex mMutex;
        std::vector<icu::Locale> mPreferredLocales;
        std::map<std::tuple<std::string, std::string>, std::shared_ptr<MessageBundles>, std::less<>> mCache;
        GmstLoader mGmstLoader;
    };

}

#endif // COMPONENTS_L10N_MANAGER_H
