#ifndef OPENMW_COMPONENTS_SCENEUTIL_ANIMBLENDRULES_HPP
#define OPENMW_COMPONENTS_SCENEUTIL_ANIMBLENDRULES_HPP

#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <components/vfs/manager.hpp>

namespace SceneUtil
{
    class AnimBlendRules
    {
    public:
        struct BlendRule
        {
            std::string mFromGroup;
            std::string mFromKey;
            std::string mToGroup;
            std::string mToKey;
            float mDuration;
            std::string mEasing;
            // Sequence fades follow the clip clock when weapon speed changes.
            bool mAnimationTime = false;
        };

        AnimBlendRules() = default;
        explicit AnimBlendRules(std::vector<BlendRule> rules);

        void addOverrideRules(const AnimBlendRules& overrideRules);

        std::optional<BlendRule> findBlendingRule(
            std::string fromGroup, std::string fromKey, std::string toGroup, std::string toKey) const;

        const std::vector<BlendRule>& getRules() const { return mRules; }

        // Optional scratch space for a single thread reading a batch of files with identical rules.
        using ParseCache = std::unordered_map<std::string, std::shared_ptr<const AnimBlendRules>>;
        static std::shared_ptr<AnimBlendRules> fromFile(
            const VFS::Manager* vfs, VFS::Path::NormalizedView yamlpath, ParseCache* parsed = nullptr);

    private:
        std::vector<BlendRule> mRules;

        inline bool fitsRuleString(const std::string_view str, const std::string_view ruleStr) const;
    };
}

#endif
