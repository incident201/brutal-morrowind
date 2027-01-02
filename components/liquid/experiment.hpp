#ifndef OPENMW_COMPONENTS_LIQUID_EXPERIMENT_H
#define OPENMW_COMPONENTS_LIQUID_EXPERIMENT_H

#include "simulation.hpp"

#include <string>

namespace Liquid
{
    struct Aim
    {
        Vec eye, direction;
        float nearClip = 1;
        Vec right{};
    };

    // Optional interactive client of the simulation. No console, camera or
    // input dependency in the simulation itself.
    class Experiment
    {
    public:
        Experiment();
        static std::string help(std::string_view command);
        std::string execute(std::string_view args, std::optional<Aim> aim);
        std::string stats() const;
        void clear();
        void unload(float minX, float minY, float maxX, float maxY);
        bool idle() const { return mPending.empty() && mSimulation.empty(); }
        void measure(BufferUsage& bytes) const
        {
            mSimulation.measure(bytes);
            bytes.add(true, mPending);
        }
        unsigned pending() const { return static_cast<unsigned>(mPending.size()); }
        bool overlay() const { return mOverlay; }
        std::string_view name() const { return mName; }
        std::uint32_t seed() const { return mSeed.value_or(mLastSeed); }
        const Simulation& simulation() const { return mSimulation; }
        Simulation& simulation() { return mSimulation; }
        std::string update(const Scene& scene, const Aim& aim, float dt, double recentCostMs);

    private:
        enum class Action
        {
            Spawn,
            Drop,
            Throw,
            Burst,
            Spray,
            Stream,
            Rain,
            Stress
        };
        struct FormSetting
        {
            enum Axis
            {
                Up,
                Side,
                Forward
            };
            Axis axis = Up;
            float aspect = 0; // Automatic
        };
        struct Recipe
        {
            Action action;
            Emission emission;
            FormSetting form;
            float distance = 0;
            unsigned count = 1;
        };
        struct Command
        {
            Recipe recipe;
            Aim aim;
            Id source;
        };
        Simulation mSimulation;
        std::vector<Command> mPending;
        std::shared_ptr<const Material> mMaterial = std::make_shared<Material>();
        std::string mName = "water";
        FormSetting mForm;
        float mDryTime = 0.f;
        float mEvaporationRate = 1.f;
        std::optional<Recipe> mLast;
        std::optional<std::uint32_t> mSeed;
        std::uint32_t mSequence, mLastSeed = 0;
        bool mOverlay = false;

        std::string show() const;
        std::string launch(const Scene& scene, const Command& command);
        std::string stress(const Scene& scene, const Command& command, const Hit& target);
        std::optional<Vec> nozzle(const Scene& scene, const Aim& aim, float size, bool stream);
    };
}
#endif
