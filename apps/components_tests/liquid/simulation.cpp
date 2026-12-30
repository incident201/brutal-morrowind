#include <gtest/gtest.h>
#include <limits>

#include <components/liquid/simulation.hpp>
#include <components/misc/constants.hpp>

namespace
{
    using namespace Liquid;
    constexpr float meter = Constants::UnitsPerMeter;

    struct Plane : Scene
    {
        bool active(const Vec&) const override { return true; }
        Hit cast(const Vec& from, const Vec& to, float size, bool) const override
        {
            if (to.z() > size)
                return {};
            Vec p = from + (to - from) * ((size - from.z()) / (to.z() - from.z()));
            p.z() = 0;
            return { Surface::Static, p, { 0, 0, 1 } };
        }
    };

    TEST(Liquid, SizeAndVacuum)
    {
        EXPECT_NEAR(radius(1) / meter, .006204, .000001);
        EXPECT_NEAR(radius(250) / meter, .03908, .00001);
        auto m = std::make_shared<Material>();
        m->drag = 0;
        for (int fps : { 30, 60, 120 })
        {
            Simulation s;
            s.emit({ { 200000, 0, 10 * meter }, { 10 * meter, 0, 0 }, 250, m });
            for (int i = 0; i < fps; ++i)
            {
                s.beginFrame();
                s.advance(Plane{}, 1.f / fps);
            }
            ASSERT_EQ(s.drops().size(), 1);
            const auto& d = s.drops().front();
            EXPECT_NEAR(d.position.x(), 200000.0 + 10 * meter, meter * .001);
            EXPECT_NEAR(d.position.z(), 10 * meter - .5 * Constants::GravityUnits, meter * .001);
            const auto p = d.position;
            s.advance(Plane{}, 0);
            EXPECT_EQ(p, d.position);
        }
    }

    TEST(Liquid, SweptFirstImpact)
    {
        float location = 0;
        for (int fps : { 30, 60, 120 })
        {
            Simulation s;
            s.emit({ { 0, 0, 2 * meter }, { 10 * meter, 0, 0 }, 250, std::make_shared<Material>() });
            for (int i = 0; i < fps && !s.empty(); ++i)
            {
                s.beginFrame();
                s.advance(Plane{}, 1.f / fps);
            }
            ASSERT_TRUE(s.empty());
            ASSERT_EQ(s.contacts().size(), 1);
            const auto& c = s.contacts().front();
            EXPECT_EQ(c.point.z(), 0);
            if (location != 0)
                EXPECT_NEAR(c.point.x(), location, meter * .02);
            location = c.point.x();
            s.beginFrame();
            s.advance(Plane{}, .2f);
            EXPECT_TRUE(s.contacts().empty());
        }
    }
}

TEST(Liquid, MaterialRanges)
{
    using namespace Liquid;
    for (auto name : { "water", "oil", "viscous", "slime", "opaque", "luminous" })
    {
        ASSERT_TRUE(profile(name));
        EXPECT_TRUE(profile(name)->valid());
    }
    EXPECT_FALSE(profile("healing"));
    Material m;
    for (const auto& p : parameters())
    {
        m = Material{};
        m.*p.member = p.max + 1.f;
        EXPECT_FALSE(m.valid()) << p.name;
        m.*p.member = std::numeric_limits<float>::quiet_NaN();
        EXPECT_FALSE(m.valid()) << p.name;
    }
    m = Material{};
    m.minRadius = m.maxRadius + 1;
    EXPECT_FALSE(m.valid());
    m = Material{};
    m.color.x() = -1;
    EXPECT_FALSE(m.valid());
}
