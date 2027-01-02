#include "brutalblood.hpp"
#include "bloodrecords.hpp"

#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwworld/cellstore.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/inventorystore.hpp"
#include "../mwworld/timestamp.hpp"
#include "../mwworld/worldmodel.hpp"
#include "npcanimation.hpp"
#include "renderprewarm.hpp"
#include "vismask.hpp"

#include <components/debug/debuglog.hpp>
#include <components/esm3/loadcrea.hpp>
#include <components/esm3/loadnpc.hpp>
#include <components/misc/constants.hpp>
#include <components/resource/imagemanager.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/resource/scenemanager.hpp>
#include <components/sceneutil/decalprojector.hpp>
#include <components/sceneutil/depth.hpp>
#include <components/sceneutil/statesetupdater.hpp>
#include <components/sceneutil/texturetype.hpp>
#include <components/settings/values.hpp>
#include <components/vfs/manager.hpp>

#include <osg/BlendFunc>
#include <osg/BoundingBox>
#include <osg/ColorMask>
#include <osg/Geometry>
#include <osg/MatrixTransform>
#include <osg/PolygonOffset>
#include <osg/PositionAttitudeTransform>
#include <osg/TexMat>
#include <osg/Texture2D>
#include <osgUtil/IncrementalCompileOperation>
#include <osgUtil/RenderBin>
#include <osgUtil/RenderLeaf>
#include <osgUtil/StateGraph>

#include <algorithm>
#include <bitset>
#include <set>
#include <tuple>
#include <unordered_map>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <utility>

namespace MWRender
{
    namespace
    {
        BrutalBlood* sInstance = nullptr;
        constexpr std::size_t MaxBloodString = 1024;
        constexpr std::size_t MaxSavedItems = 4096;
        // Three indices, three weights, and two UV coordinates per serialized anchor.
        constexpr std::size_t AnchorBytes = 8 * sizeof(std::uint32_t);

        using BucketKey = std::tuple<int, int, int>;

        BucketKey splatBucket(const osg::Node* node)
        {
            const auto origin = static_cast<const osg::MatrixTransform*>(node)->getMatrix().getTrans();
            const auto bucketCoord = [](float v) -> int {
                if (!std::isfinite(v))
                    return 0;
                const double scaled = std::floor(static_cast<double>(v) / 1024.0);
                return static_cast<int>(std::clamp(scaled, -1e6, 1e6));
            };
            return { bucketCoord(origin.x()), bucketCoord(origin.y()), bucketCoord(origin.z()) };
        }

        template <class Callback>
        void forEachWorldBloodFrame(std::string_view data, Callback&& onFrame)
        {
            data.remove_prefix(4);
            while (!data.empty())
            {
                std::array<std::uint32_t, 4> header;
                if (data.size() < BloodRecords::HeaderBytes)
                {
                    ESM::SaveRecovery::discard("Truncated blood frame header");
                    break;
                }
                std::memcpy(header.data(), data.data(), BloodRecords::HeaderBytes);
                data.remove_prefix(BloodRecords::HeaderBytes);
                auto [type, size, inverse, crc] = header;
                if (size != ~inverse)
                {
                    const auto matches = [&](std::uint32_t n) {
                        return n <= data.size() && (ESM::SaveRecovery::checksum(data.substr(0, n)) ^ type) == crc;
                    };
                    ESM::SaveRecovery::discard("Damaged length in blood store");
                    if (!matches(size))
                    {
                        if (!matches(~inverse))
                            break;
                        size = ~inverse;
                    }
                }
                if (size > data.size())
                {
                    ESM::SaveRecovery::discard("Truncated blood store");
                    break;
                }
                const auto payload = data.substr(0, size);
                data.remove_prefix(size);
                if (type > BloodRecords::Pool || (ESM::SaveRecovery::checksum(payload) ^ type) != crc)
                {
                    ESM::SaveRecovery::discard("Damaged blood mark");
                    continue;
                }
                onFrame(BloodRecords::Type(type), payload);
            }
        }
        // Splatters are rebuilt only near the player; farther ones stay as records.
        constexpr float BuildRange = 6000.f, UnloadRange = 7500.f;
        constexpr std::size_t MaxPools = 96, MaxPrints = 384, MaxShoeOwners = 128, MaxQueuedSteps = 96;
        constexpr float PoolGrowthSeconds = 7.f, SoleDrySeconds = 13.f, PoolSourceSeconds = 12.f;
        constexpr float CutPoolSourceSeconds = 18.f;
        constexpr double PoolWetHours = .45, SoleWetHours = .2;
        using Mark = BrutalBlood::Mark;
        using RainExposure = BrutalBlood::RainExposure;

        enum SoleStyle : unsigned { BareFoot, Shoe, ArmouredBoot };

        // Exterior splatters wash away in about an hour of rain.
        constexpr double SplatWashHours = 1.;
        constexpr double DryStartHours = .1, DryDurationHours = 3.;

        double washHours(Mark mark)
        {
            return mark == Mark::Footprint ? .45 : SplatWashHours;
        }

        bool validSplat(const BrutalBlood::Splat& s)
        {
            constexpr float MaxCoord = 1e8f;
            const auto validCoord = [](const osg::Vec3f& v) {
                return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z())
                    && std::abs(v.x()) < MaxCoord && std::abs(v.y()) < MaxCoord && std::abs(v.z()) < MaxCoord;
            };
            const auto validAxis = [](const osg::Vec3f& v) {
                if (!std::isfinite(v.x()) || !std::isfinite(v.y()) || !std::isfinite(v.z())
                    || std::abs(v.x()) > 4.f || std::abs(v.y()) > 4.f || std::abs(v.z()) > 4.f)
                    return false;
                const float len2 = v.length2();
                return std::isfinite(len2) && len2 >= .5f && len2 <= 4.f;
            };
            if (s.worldspace.size() > MaxBloodString)
                return false;
            if (!validCoord(s.position) || !validAxis(s.normal) || !validAxis(s.tangent))
                return false;
            if (!(s.width > 0.f && s.width < 1000.f) || !(s.height > 0.f && s.height < 1000.f))
                return false;
            if (!(s.opacity >= 0.f && s.opacity <= 1.f))
                return false;
            if (!std::isfinite(s.hour) || !std::isfinite(s.wash) || s.wash < 0.)
                return false;
            if (s.exposure > RainExposure::Exposed || !std::isfinite(s.pendingRain) || s.pendingRain < 0.
                || s.pendingRain > washHours(s.mark) || (s.pendingRain > 0. && s.exposure != RainExposure::Unchecked))
                return false;
            if (s.mark == Mark::Imported
                && (s.style < BrutalBlood::Style_World || s.style >= BrutalBlood::Style_Count))
                return false;
            if (s.mark == Mark::Footprint && s.style > ArmouredBoot)
                return false;
            return true;
        }

        std::string texturePath(unsigned style)
        {
            if (style == BrutalBlood::Style_Slash)
                return "textures/brutal_dm/model_blood_slash.png";
            if (style == BrutalBlood::Style_Small)
                return "textures/brutal_dm/model_blood_small.png";
            return "textures/brutal_dm/world_blood_" + std::to_string(style - BrutalBlood::Style_World + 1) + ".png";
        }

        struct Writer
        {
            std::string data;
            void u32(std::uint32_t n)
            {
                for (unsigned i = 0; i < 4; ++i)
                    data.push_back(char((n >> (i * 8)) & 255));
            }
            void f32(float f)
            {
                std::uint32_t n;
                std::memcpy(&n, &f, 4);
                u32(n);
            }
            void f64(double f)
            {
                std::uint64_t n;
                std::memcpy(&n, &f, 8);
                u32(std::uint32_t(n));
                u32(std::uint32_t(n >> 32));
            }
            void vec(const osg::Vec3f& v)
            {
                for (unsigned i = 0; i < 3; ++i)
                    f32(v[i]);
            }
            void string(const std::string& s)
            {
                u32(s.size());
                data += s;
            }
        };

        struct Reader
        {
            std::string_view data;
            std::size_t p = 4;
            std::uint32_t u32()
            {
                if (p + 4 > data.size())
                    throw std::runtime_error("Truncated blood record");
                std::uint32_t n = 0;
                for (unsigned i = 0; i < 4; ++i)
                    n |= std::uint32_t(static_cast<unsigned char>(data[p++])) << (i * 8);
                return n;
            }
            float f32()
            {
                const auto n = u32();
                float f;
                std::memcpy(&f, &n, 4);
                if (!std::isfinite(f))
                    throw std::runtime_error("Nonfinite blood record");
                return f;
            }
            bool tryF32(float& out)
            {
                const auto n = u32();
                std::memcpy(&out, &n, 4);
                return std::isfinite(out);
            }
            double f64()
            {
                std::uint64_t n = u32();
                n |= std::uint64_t(u32()) << 32;
                double f;
                std::memcpy(&f, &n, 8);
                if (!std::isfinite(f))
                    throw std::runtime_error("Nonfinite blood record");
                return f;
            }
            osg::Vec3f vec()
            {
                osg::Vec3f v;
                for (unsigned i = 0; i < 3; ++i)
                    v[i] = f32();
                return v;
            }
            std::string string()
            {
                const auto size = u32();
                if (size > MaxBloodString || size > data.size() - p)
                    throw std::runtime_error("Invalid blood record string");
                std::string s(data.substr(p, size));
                p += size;
                return s;
            }
        };

        float smooth(float x)
        {
            x = std::clamp(x, 0.f, 1.f);
            return x * x * (3.f - 2.f * x);
        }

        Mark budgetGroup(Mark mark)
        {
            return mark == Mark::Imported ? Mark::Spray : mark;
        }

        std::size_t markLimit(Mark group)
        {
            switch (group)
            {
                case Mark::Pool: return MaxPools;
                case Mark::Footprint: return MaxPrints;
                default: return BrutalBlood::MaxSplats;
            }
        }

        bool worldBloodEnabled()
        {
            return Settings::game().mBrutalEnabled && Settings::game().mBrutalWorldBlood;
        }

        float maskRandom(std::uint32_t& seed)
        {
            seed = seed * 1664525u + 1013904223u;
            return float(seed >> 8) / 16777216.f;
        }

        unsigned maskVariant(std::uint32_t seed)
        {
            return (seed >> 1) % 16;
        }

        std::uint32_t maskSeed(std::uint32_t seed, Mark mark)
        {
            // Only footprints use the low bit to distinguish left and right.
            return ((maskVariant(seed) + 1) * 0x9e3779b9u & ~1u)
                | (mark == Mark::Footprint ? seed & 1u : 0u);
        }

        unsigned footprintAmount(float opacity)
        {
            return std::clamp(int(std::lround(opacity * 4.f)), 1, 4);
        }

        std::uint64_t maskKey(const BrutalBlood::Splat& splat)
        {
            const bool footprint = splat.mark == Mark::Footprint;
            return (std::uint64_t(splat.mark) << 32)
                | (std::uint64_t(footprint ? splat.style : 0u) << 16)
                | (footprint ? (footprintAmount(splat.opacity) - 1u) << 9 : 0u)
                | (unsigned(splat.mark == Mark::Pool && splat.porous) << 8)
                | (maskVariant(splat.seed) << 1) | (footprint ? splat.seed & 1u : 0u);
        }

        float textureNoise(float x, float y, std::uint32_t seed)
        {
            const int col = int(std::floor(x)), row = int(std::floor(y));
            const float u = smooth(x - float(col)), v = smooth(y - float(row));
            const auto value = [seed](int a, int b) {
                auto key = seed ^ (std::uint32_t(a) * 73856093u) ^ (std::uint32_t(b) * 19349663u);
                return maskRandom(key);
            };
            return std::lerp(std::lerp(value(col, row), value(col + 1, row), u),
                std::lerp(value(col, row + 1), value(col + 1, row + 1), u), v);
        }

        struct Ellipse
        {
            float x, y, rx, ry;

            float distance(float sampleX, float sampleY) const
            {
                const float dx = (sampleX - x) / rx, dy = (sampleY - y) / ry;
                return dx * dx + dy * dy;
            }
        };

        struct PoolMask
        {
            std::array<Ellipse, 4> lobes;
            float phase;
            float edge;

            float coverage(float x, float y) const
            {
                // Low frequencies push out uneven tongues of fluid. Finer ripples break their edges.
                const float sx = x + .080f * std::sin(8.f * y + phase)
                    + .040f * std::sin(19.f * y + 12.f * x + phase)
                    + .017f * std::sin(42.f * y - 28.f * x - phase);
                const float sy = y + .069f * std::sin(10.f * x - phase)
                    + .036f * std::sin(22.f * x - 9.f * y)
                    + .018f * std::sin(39.f * x + 35.f * y + phase);
                float distance = 8.f;
                for (const auto& lobe : lobes)
                {
                    const float d = lobe.distance(sx, sy);
                    const float blend = std::max(.32f - std::abs(distance - d), 0.f) / .32f;
                    distance = std::min(distance, d) - .08f * blend * blend;
                }
                const float border = 1.025f + .049f * std::sin(32.f * x + 31.f * y + phase);
                const float transition = edge * (.85f + .19f * std::sin(9.f * x + 10.f * y - phase));
                return smooth((border - distance) / transition);
            }
        };

        PoolMask poolMask(std::uint32_t seed, bool porous)
        {
            const float side = maskRandom(seed) < .5f ? -1.f : 1.f;
            const float phase = maskRandom(seed) * 6.2831853f;
            const float leftY = (.09f + .19f * maskRandom(seed)) * side;
            const float rightY = (.10f + .25f * maskRandom(seed)) * -side;
            return { { Ellipse{ -.04f, 0.f, .52f, .55f + .10f * maskRandom(seed) },
                         Ellipse{ -.38f, leftY, .39f, .36f + .12f * maskRandom(seed) },
                         Ellipse{ .38f, rightY, .35f + .05f * maskRandom(seed), .33f + .13f * maskRandom(seed) },
                         Ellipse{ -.30f + .57f * maskRandom(seed), side * (.46f + .10f * maskRandom(seed)),
                             .12f + .12f * maskRandom(seed), .18f + .09f * maskRandom(seed) } },
                phase, porous ? .27f : .15f };
        }

        std::vector<Ellipse> sprayMask(std::uint32_t seed)
        {
            std::vector<Ellipse> drops;
            const unsigned count = 5 + seed % 7;
            drops.reserve(count + 2);
            drops.push_back({ -.20f + .26f * maskRandom(seed), -.23f + .46f * maskRandom(seed),
                .21f + .21f * maskRandom(seed), .18f + .22f * maskRandom(seed) });
            if (maskRandom(seed) > .42f)
                drops.push_back({ .18f + .18f * maskRandom(seed), -.25f + .50f * maskRandom(seed),
                    .13f + .15f * maskRandom(seed), .11f + .16f * maskRandom(seed) });
            for (unsigned i = 0; i < count; ++i)
            {
                const float angle = maskRandom(seed) * 6.2831853f;
                const float radius = .31f + .53f * maskRandom(seed);
                const float size = .023f + .115f * std::pow(maskRandom(seed), 2.f);
                drops.push_back({ std::cos(angle) * radius, std::sin(angle) * radius * .93f, size,
                    size * (.58f + .71f * maskRandom(seed)) });
            }
            return drops;
        }

        float footprintMask(float x, float y, unsigned style, bool left, float amount, float pressure, float grit)
        {
            y *= left ? 1.f : -1.f;
            x += .076f * (pressure - .5f) + .032f * std::sin(12.f * y);
            y += .094f * (grit - .5f) + .027f * std::sin(15.f * x + y);
            const bool bare = style == BareFoot;
            const Ellipse heel{ -.49f, -.11f, .32f, bare ? .49f : .63f };
            const Ellipse ball{ .25f, .04f, bare ? .35f : .53f, bare ? .70f : .76f };
            const Ellipse arch{ -.14f, -.25f, .32f, .36f };
            float distance = std::min(heel.distance(x, y), ball.distance(x, y));
            if (bare)
            {
                distance = std::min(distance, arch.distance(x, y));
                for (int i = 0; i < 5; ++i)
                {
                    const Ellipse toe{ .74f - .052f * float(i), .51f - .24f * float(i),
                        .15f - .016f * float(i), .135f - .011f * float(i) };
                    distance = std::min(distance, toe.distance(x, y));
                }
            }
            float alpha = smooth((.92f + .14f * grit - distance) * 4.f);
            if (style == ArmouredBoot && std::abs(y) > .15f + .13f * (grit - .5f))
            {
                const float groove = (x + .15f * std::abs(y) + .05f * (grit - .5f)) * 19.f + .45f * y;
                alpha *= .51f + .49f * smooth((std::sin(groove) + .09f) * 2.3f);
            }
            // The ball and heel carry more pressure. Drier soles transfer only in isolated patches.
            const float contact = .69f * pressure + .31f * grit + .15f * std::abs(x) + .04f * y;
            const float minimum = .65f - .24f * amount;
            alpha *= .10f + .90f * smooth((contact - minimum) * 3.85f);
            return alpha;
        }

        osg::ref_ptr<osg::Image> makeMask(const BrutalBlood::Splat& splat)
        {
            const int size = splat.mark == Mark::Pool ? 128 : 64;
            auto image = osg::ref_ptr<osg::Image>(new osg::Image);
            image->allocateImage(size, size, 1, GL_RGBA, GL_UNSIGNED_BYTE);
            const auto drops = splat.mark == Mark::Spray ? sprayMask(splat.seed) : std::vector<Ellipse>{};
            const auto pool = poolMask(splat.seed, splat.porous);
            for (int j = 1; j + 1 < size; ++j)
                for (int i = 1; i + 1 < size; ++i)
                {
                    const float x = (float(i) + .5f) * 2.f / float(size) - 1.f;
                    const float y = (float(j) + .5f) * 2.f / float(size) - 1.f;
                    auto pixelSeed = splat.seed ^ (std::uint32_t(i) * 73856093u)
                        ^ (std::uint32_t(j) * 19349663u);
                    const float grain = maskRandom(pixelSeed);
                    const bool footprint = splat.mark == Mark::Footprint;
                    const float grit = textureNoise(x * 16.f, y * 18.f, splat.seed ^ 0x9c773u);
                    const float blotches = textureNoise(x * 4.3f, y * 4.8f, splat.seed);
                    float coverage = 0.f;
                    if (splat.mark == Mark::Pool)
                        coverage = pool.coverage(x, y);
                    else if (footprint)
                        coverage = footprintMask(x, y, splat.style, (splat.seed & 1u) != 0, splat.opacity, blotches, grit);
                    else
                    {
                        const float driftX = x + .027f * std::sin(21.f * y + pool.phase)
                            + .013f * std::sin(35.f * x - 38.f * y);
                        const float driftY = y + .029f * std::sin(19.f * x - pool.phase)
                            + .015f * std::sin(31.f * x + 27.f * y);
                        for (const auto& drop : drops)
                            coverage = std::max(coverage,
                                smooth((.93f + .20f * grit - drop.distance(driftX, driftY)) * 4.2f));
                    }
                    auto* pixel = image->data(i, j);
                    if (footprint)
                    {
                        const float pigment = .58f * blotches + .34f * grit + .08f * grain;
                        pixel[0] = static_cast<unsigned char>(108.f - 53.f * pigment);
                        pixel[1] = static_cast<unsigned char>(27.f - 18.f * pigment);
                        pixel[2] = static_cast<unsigned char>(23.f - 16.f * pigment);
                        // The quantized amount shapes dry sole patches; exact
                        // per-stamp opacity is applied once by the vertex color.
                        pixel[3] = static_cast<unsigned char>(255.f * coverage * (.88f + .12f * grain));
                    }
                    else
                    {
                        // Dense patches of blood and the fine, translucent rim share the same outline.
                        const float density = .71f * blotches + .23f * grit + .06f * grain;
                        const float film = smooth((coverage - .08f) * 1.27f);
                        const float body = film * (.49f + .51f * smooth((density - .13f) * 1.5f));
                        pixel[0] = static_cast<unsigned char>(105.f - 83.f * body);
                        pixel[1] = static_cast<unsigned char>(28.f - 24.f * body);
                        pixel[2] = static_cast<unsigned char>(21.f - 17.f * body);
                        pixel[3] = static_cast<unsigned char>(255.f * coverage * splat.opacity * (.94f + .06f * grit));
                    }
                }
            // Clamp-to-edge samples a transparent border as the pool grows inside its projection.
            for (int i = 0; i < size; ++i)
                for (auto* pixel : { image->data(i, 0), image->data(i, size - 1), image->data(0, i),
                         image->data(size - 1, i) })
                    std::fill_n(pixel, 4, 0);
            return image;
        }

        osg::ref_ptr<osg::Texture2D> decalTexture(Resource::ResourceSystem& resources, osg::Image* image)
        {
            auto texture = osg::ref_ptr<osg::Texture2D>(new osg::Texture2D(image));
            texture->setWrap(osg::Texture::WRAP_S, osg::Texture::CLAMP_TO_EDGE);
            texture->setWrap(osg::Texture::WRAP_T, osg::Texture::CLAMP_TO_EDGE);
            resources.getSceneManager()->applyFilterSettings(texture);
            return texture;
        }

        RainExposure initialExposure(const MWWorld::Cell& cell)
        {
            return cell.isExterior() || cell.isQuasiExterior() ? RainExposure::Unchecked : RainExposure::Interior;
        }

        bool redBlood(const MWWorld::Ptr& actor)
        {
            if (actor.getType() == ESM::NPC::sRecordId)
                return actor.get<ESM::NPC>()->mBase->mBloodType == 0;
            if (actor.getType() == ESM::Creature::sRecordId)
                return actor.get<ESM::Creature>()->mBase->mBloodType == 0;
            return false;
        }

        osg::Vec3f planarDirection(osg::Vec3f direction, const osg::Vec3f& normal)
        {
            direction -= normal * (direction * normal);
            if (direction.normalize() < 1e-3f)
            {
                direction = osg::Z_AXIS ^ normal;
                if (direction.normalize() < 1e-3f)
                    direction = osg::X_AXIS;
            }
            return direction;
        }

        // Read the active uniform stack, including camera overrides. A missing
        // or ambiguous value must retain the restoration draw.
        float bloodFogStart(const osg::State& state)
        {
            const auto& uniforms = state.getUniformMap();
            const auto read = [&](const char* name, auto& value) {
                const auto it = uniforms.find(name);
                return it != uniforms.end() && !it->second.uniformVec.empty()
                    && it->second.uniformVec.back().first->get(value);
            };
            bool water;
            float depth, start, end;
            if (!read("waterEnabled", water) || water || !read("fog.depth", depth) || !(depth < 0.f)
                || !read("fog.start", start) || !read("fog.end", end) || !(end >= start))
                return 0.f;
            return start;
        }

        // A draw can skip fog restoration only when its entire local envelope is
        // before the shader's fog onset. Use the evaluated modelview (also for
        // first-person weapons); centre depth alone misses large/rotated decals.
        bool bloodFogPassNeeded(const osg::BoundingBox& bounds, const osg::Matrix& modelview,
            float fogStart, bool exponential, bool radial, bool skyBlending)
        {
            // Sky colour is a separate veil; retain its pass conservatively.
            if (skyBlending || !(fogStart > 0.f) || !bounds.valid())
                return true;
            const double onset = fogStart * (exponential ? .5 : 1.);
            for (unsigned i = 0; i < 8; ++i)
            {
                const osg::Vec3d point = osg::Vec3d(bounds.corner(i)) * modelview;
                const double distance = radial || exponential ? point.length() : std::abs(point.z());
                if (!std::isfinite(distance) || distance >= onset)
                    return true;
            }
            return false;
        }

        // Two-pass DecalModulate draw callback: each non-overlapping decal leaf
        // first multiplies the already-fogged framebuffer by the blood factor,
        // then adds back (1 - factor) * fogVeil so fog in front of the surface
        // is preserved instead of darkened.
        class BloodDecalBinCallback final : public osgUtil::RenderBin::DrawCallback
        {
        public:
            BloodDecalBinCallback()
                : mFogPassState(new osg::StateSet)
            {
                constexpr auto flags
                    = osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE | osg::StateAttribute::PROTECTED;
                mFogPassState->setAttributeAndModes(new osg::BlendFunc(GL_ONE, GL_ONE, GL_ZERO, GL_ONE), flags);
                mFogPassState->addUniform(new osg::Uniform("bloodFogPass", true), flags);
            }

            void drawImplementation(
                osgUtil::RenderBin* bin, osg::RenderInfo& renderInfo, osgUtil::RenderLeaf*& previous) override
            {
                osg::State& state = *renderInfo.getState();
                const auto& fog = Settings::fog();
                const bool exponentialFog = fog.mExponentialFog;
                const bool radialFog = fog.mRadialFog;
                const bool skyBlending = fog.mSkyBlending;

                unsigned int insertStateSetPosition = 0;
                const bool hasBinState = bin->getStateSet() != nullptr;
                if (hasBinState)
                {
                    unsigned int numToPop = (previous && previous->_parent)
                        ? osgUtil::StateGraph::numToPop(previous->_parent)
                        : 0;
                    if (numToPop > 1)
                        --numToPop;
                    const unsigned int stackSize = state.getStateSetStackSize();
                    insertStateSetPosition = numToPop <= stackSize ? (stackSize - numToPop) : 0;
                    state.insertStateSet(insertStateSetPosition, bin->getStateSet());
                }

                auto& bins = bin->getRenderBinList();
                auto binIt = bins.begin();
                for (; binIt != bins.end() && binIt->first < 0; ++binIt)
                    binIt->second->draw(renderInfo, previous);

                auto drawLeaf = [&](osgUtil::RenderLeaf* leaf) {
                    if (!leaf || !leaf->_drawable)
                        return;
                    leaf->render(renderInfo, previous);
                    previous = leaf;
                    if (!skyBlending && leaf->_modelview
                        && !bloodFogPassNeeded(leaf->_drawable->getBoundingBox(), *leaf->_modelview,
                            bloodFogStart(state), exponentialFog, radialFog, skyBlending))
                        return;
                    const osg::StateSet* leafState = leaf->_parent ? leaf->_parent->getStateSet() : nullptr;
                    if (leafState)
                        state.pushStateSet(leafState);
                    state.pushStateSet(mFogPassState.get());
                    state.apply();
                    leaf->_drawable->draw(renderInfo);
                    state.popStateSet();
                    if (leafState)
                        state.popStateSet();
                    state.apply(leafState);
                };

                for (auto* leaf : bin->getRenderLeafList())
                    drawLeaf(leaf);
                for (auto* sg : bin->getStateGraphList())
                    for (auto& leaf : sg->_leaves)
                        drawLeaf(leaf.get());

                for (; binIt != bins.end(); ++binIt)
                    binIt->second->draw(renderInfo, previous);

                if (hasBinState)
                {
                    state.removeStateSet(insertStateSetPosition);
                    if (previous)
                        osgUtil::StateGraph::moveStateGraph(state, previous->_parent, nullptr);
                    previous = nullptr;
                }
            }

        private:
            osg::ref_ptr<osg::StateSet> mFogPassState;
        };

        void ensureBloodDecalRenderBin()
        {
            if (osgUtil::RenderBin::getRenderBinPrototype("BloodDecal"))
                return;
            osg::ref_ptr<osgUtil::RenderBin> bin(new osgUtil::RenderBin);
            bin->setDrawCallback(new BloodDecalBinCallback);
            osgUtil::RenderBin::addRenderBinPrototype("BloodDecal", bin);
        }
    }

    // All visible splats share one worldspace and one rain clock. Their saved
    // wash amounts stay authoritative when geometry is unloaded or recreated.
    class BrutalBlood::SplatClock final : public SceneUtil::StateSetUpdater
    {
    public:
        void advance(double hour, double rain, bool empty)
        {
            // Keep float shader times relative even in very old saves.
            if (empty)
            {
                mOrigin = hour;
                mRain = 0.;
            }
            else
                mRain += rain;
            mTime.set(float(mRain), float((hour - mOrigin) / DryDurationHours));
        }

        osg::Vec4f parameters(const Splat& splat) const
        {
            const double duration = washHours(splat.mark);
            const double rate = splat.exposure == RainExposure::Exposed ? 1. / duration : 0.;
            return osg::Vec4f(float(splat.wash / duration - mRain * rate),
                float((mOrigin - splat.hour - DryStartHours) / DryDurationHours),
                splat.mark == Mark::Imported ? 1.f : splat.opacity, float(rate));
        }

        void setDefaults(osg::StateSet* state) override
        {
            state->addUniform(new osg::Uniform("bloodSplatTime", osg::Vec2f()));
        }

        void apply(osg::StateSet* state, osg::NodeVisitor*) override
        {
            state->getUniform("bloodSplatTime")->set(mTime);
        }

    private:
        double mOrigin = 0., mRain = 0.;
        osg::Vec2f mTime;
    };

    BrutalBlood::BrutalBlood(
        Resource::ResourceSystem* resourceSystem, osg::Group* parent, EffectManager* effects, SceneAccess access)
        : mResourceSystem(resourceSystem)
        , mParent(parent)
        , mSplatRoot(new osg::Group)
        , mSplatClock(new SplatClock)
        , mEffects(effects)
        , mAccess(std::move(access))
    {
        mSplatRoot->setName("Brutal blood splatters");
        mSplatRoot->setNodeMask(Mask_Effect);
        mSplatRoot->addUpdateCallback(mSplatClock);
        mParent->addChild(mSplatRoot);
        mStyleAvailable.fill(-1);
        sInstance = this;
    }

    BrutalBlood::~BrutalBlood()
    {
        if (sInstance == this)
            sInstance = nullptr;
        mPrewarmDraw.reset();
        mPrewarmTransform = nullptr;
        mParent->removeChild(mSplatRoot);
    }

    BrutalBlood* BrutalBlood::get()
    {
        return sInstance;
    }

    bool BrutalBlood::hasStyle(unsigned style)
    {
        if (style >= Style_Count)
            return false;
        if (mStyleAvailable[style] < 0)
            mStyleAvailable[style] = mResourceSystem && mResourceSystem->getVFS()
                && mResourceSystem->getVFS()->exists(VFS::Path::Normalized(texturePath(style)));
        return mStyleAvailable[style] == 1;
    }

    osg::ref_ptr<osg::StateSet> BrutalBlood::createState(osg::Image* image, DecalSurface surface)
    {
        if (!mResourceSystem || !mResourceSystem->getSceneManager() || !image)
            return nullptr;
        // Same look as the wounds on bodies: Dark Messiah's DecalModulate,
        // multiplying the already lit surface around a neutral grey.
        const auto texture = decalTexture(*mResourceSystem, image);
        if (surface == DecalSurface::CutRim)
            texture->setWrap(osg::Texture::WRAP_S, osg::Texture::REPEAT);
        osg::ref_ptr<osg::Geometry> geometry
            = osg::createTexturedQuadGeometry(osg::Vec3f(), osg::Vec3f(1, 0, 0), osg::Vec3f(0, 0, 1));
        auto* state = geometry->getOrCreateStateSet();
        const auto flags = osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE | osg::StateAttribute::PROTECTED;
        state->setTextureAttributeAndModes(0, texture, flags);
        state->setTextureAttribute(0, new SceneUtil::TextureType("diffuseMap"), flags);
        state->setTextureAttribute(0, new osg::TexMat, flags);
        state->setAttributeAndModes(new osg::BlendFunc(GL_DST_COLOR, GL_SRC_COLOR, GL_ZERO, GL_ONE), flags);
        state->setAttributeAndModes(new SceneUtil::AutoDepth(osg::Depth::LEQUAL, 0, 1, false), flags);
        const bool wound = surface == DecalSurface::Wound || surface == DecalSurface::CutRim;
        const float offset = (SceneUtil::AutoDepth::isReversed() ? 1.f : -1.f) * (wound ? 1.f : 2.f);
        state->setAttributeAndModes(new osg::PolygonOffset(offset, offset), flags);
        state->setMode(
            GL_CULL_FACE, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE | osg::StateAttribute::PROTECTED);
        state->setAttribute(new osg::ColorMask(true, true, true, false), flags);
        ensureBloodDecalRenderBin();
        // Protected: inside the first-person depth-clearing bin this becomes a
        // nested bin drawn right after the held weapon or held severed part.
        state->setRenderBinDetails(1, "BloodDecal",
            wound ? osg::StateSet::OVERRIDE_PROTECTED_RENDERBIN_DETAILS : osg::StateSet::PROTECTED_RENDERBIN_DETAILS);
        state->addUniform(new osg::Uniform("bloodPatchColor", surface == DecalSurface::Weapon), flags);
        state->addUniform(
            new osg::Uniform("bloodFeather", surface == DecalSurface::Weapon || surface == DecalSurface::Wound), flags);
        state->addUniform(new osg::Uniform("bloodScale", 1.f), flags);
        state->addUniform(new osg::Uniform("bloodVertexData", surface == DecalSurface::World), flags);
        state->addUniform(new osg::Uniform("bloodFogPass", false), flags);
        mResourceSystem->getSceneManager()->setUpNormalsRTForStateSet(state, false);
        mResourceSystem->getSceneManager()->recreateShaders(geometry, "blooddecal");
        osg::ref_ptr<osg::StateSet> result = geometry->getStateSet();
        if (!result)
            return nullptr;
        if (auto* program = result->getAttribute(osg::StateAttribute::PROGRAM))
            result->setAttributeAndModes(program, flags);
        if (auto* compile = mResourceSystem->getSceneManager()->getIncrementalCompileOperation())
            compile->add(geometry);
        return result;
    }

    osg::StateSet* BrutalBlood::weaponState(unsigned style)
    {
        return state(style, DecalSurface::Weapon);
    }

    osg::StateSet* BrutalBlood::cutRimState()
    {
        if (mCutRimState)
            return mCutRimState;
        // A single tile wraps around the circumference. Sample the noise
        // on a circle so neither the pigment nor the outline has a seam.
        constexpr int width = 256, height = 64;
        std::uint32_t seed = 0x7b91u;
        std::array<Ellipse, 22> spots;
        for (std::size_t k = 0; k < spots.size(); ++k)
        {
            const float size = maskRandom(seed);
            if (k < 7)
                spots[k] = { maskRandom(seed), .12f + .15f * maskRandom(seed),
                    .009f + .026f * size, .17f + .33f * maskRandom(seed) };
            else
                spots[k] = { maskRandom(seed), .3f + .53f * maskRandom(seed),
                    .003f + .007f * size, .018f + .049f * size };
        }
        osg::ref_ptr<osg::Image> image = new osg::Image;
        image->allocateImage(width, height, 1, GL_RGBA, GL_UNSIGNED_BYTE);
        for (int i = 0; i < width; ++i)
        {
            const float angle = 2.f * osg::PIf * (i + .5f) / width;
            const float x = std::cos(angle), y = std::sin(angle);
            const float patch = textureNoise(1.7f * x, 1.7f * y, 0x197e2u);
            const float streak = textureNoise(4.5f * x, 4.5f * y, 0x448cu);
            for (int j = 0; j < height; ++j)
            {
                const float v = float(j) / (height - 1);
                const float fleck = textureNoise(9.f * x + 5.f * v, 9.f * y - 5.f * v, 0x4bf3u);
                const float grain = textureNoise(44.f * x + 23.f * v, 44.f * y + 32.f * v, 0x8be4u);
                const float edge = .06f + .31f * patch + .20f * streak * streak + .16f * fleck;
                float coverage = smooth((edge - v + .08f * (grain - .5f)) / .22f);
                const float u = (i + .5f) / width + .012f * (fleck - .5f) + .003f * (grain - .5f);
                for (const auto& spot : spots)
                {
                    const float distance = spot.distance(u - std::round(u - spot.x), v);
                    coverage = std::max(coverage, .83f * smooth((1.f - distance) * 2.f));
                }
                const float alpha = coverage * (.68f + .31f * grain);
                auto* pixel = image->data(i, j);
                pixel[0] = static_cast<unsigned char>(53 + 48 * fleck + 25 * grain);
                pixel[1] = static_cast<unsigned char>(5 + 13 * grain);
                pixel[2] = static_cast<unsigned char>(10 + 16 * grain);
                pixel[3] = static_cast<unsigned char>(255 * alpha);
            }
        }
        mCutRimState = createState(image, DecalSurface::CutRim);
        return mCutRimState;
    }

    osg::StateSet* BrutalBlood::wipeSmearState()
    {
        if (!mWipeSmearImage)
        {
            constexpr int w = 256, h = 128;
            auto hash2 = [](int ix, int iy) {
                std::uint32_t n = static_cast<std::uint32_t>(ix) * 374761393u
                    + static_cast<std::uint32_t>(iy) * 668265263u;
                n = (n ^ (n >> 13)) * 1274126177u;
                return static_cast<float>((n ^ (n >> 16)) & 0xffffu) / 65535.f;
            };
            auto vnoise = [&](float x, float y) {
                const int ix = static_cast<int>(std::floor(x));
                const int iy = static_cast<int>(std::floor(y));
                const float fx = x - float(ix), fy = y - float(iy);
                const float ux = fx * fx * (3.f - 2.f * fx);
                const float uy = fy * fy * (3.f - 2.f * fy);
                const float a = hash2(ix, iy), b = hash2(ix + 1, iy);
                const float c = hash2(ix, iy + 1), d = hash2(ix + 1, iy + 1);
                return (a * (1.f - ux) + b * ux) * (1.f - uy) + (c * (1.f - ux) + d * ux) * uy;
            };
            auto fbm = [&](float x, float y, int octaves) {
                float val = 0.f, amp = 0.5f, freq = 1.f;
                for (int o = 0; o < octaves; ++o)
                {
                    val += amp * vnoise(x * freq, y * freq);
                    freq *= 2.03f;
                    amp *= 0.5f;
                }
                return val;
            };
            auto step = [](float e0, float e1, float x) {
                const float t = std::clamp((x - e0) / (e1 - e0), 0.f, 1.f);
                return t * t * (3.f - 2.f * t);
            };

            osg::ref_ptr<osg::Image> image = new osg::Image;
            image->allocateImage(w, h, 1, GL_RGBA, GL_UNSIGNED_BYTE);
            auto* data = image->data();
            for (int y = 0; y < h; ++y)
            {
                const float v = (float(y) + 0.5f) / float(h);
                for (int x = 0; x < w; ++x)
                {
                    const float u = (float(x) + 0.5f) / float(w);
                    const float wobble = (fbm(u * 2.6f + 1.7f, 2.3f, 3) - 0.5f) * 0.08f;
                    const float dv = std::abs(v - 0.5f - wobble);
                    const float halfW = (0.31f - 0.13f * step(0.30f, 0.92f, u))
                        * (0.86f + 0.28f * fbm(u * 4.2f + 4.1f, 7.2f, 3));
                    const float crossProfile = 1.f - step(halfW * 0.25f, halfW, dv);
                    const float leadIn = step(0.06f, 0.30f, u + (fbm(1.3f, v * 10.f, 3) - 0.5f) * 0.12f);
                    const float tailFade = 1.f - step(0.28f, 0.94f, u);
                    const float s1 = fbm(u * 1.9f + 0.5f, v * 16.f + 3.1f, 3);
                    const float s2 = fbm(u * 3.8f + 9.2f, v * 40.f + 1.4f, 3);
                    const float s3 = fbm(u * 7.5f + 3.7f, v * 85.f + 6.2f, 2);
                    const float streaks = 0.45f * s1 + 0.35f * s2 + 0.20f * s3;
                    const float lo = 0.20f + 0.36f * step(0.35f, 0.90f, u);
                    const float streakMask = step(lo, lo + 0.42f, streaks);
                    const float grain = 0.78f + 0.22f * fbm(u * 12.f + 2.f, v * 12.f + 5.f, 3);
                    const float border = step(0.f, 0.06f, u) * step(0.f, 0.06f, 1.f - u)
                        * step(0.f, 0.08f, v) * step(0.f, 0.08f, 1.f - v);
                    const float alpha = std::clamp(
                        leadIn * (0.28f * tailFade + 0.72f * tailFade * streakMask) * crossProfile * grain * border * 1.65f,
                        0.f, 0.96f);
                    const float pool = std::clamp(alpha * 1.15f, 0.f, 1.f);
                    const int idx = (y * w + x) * 4;
                    if (alpha < 0.004f)
                    {
                        data[idx + 0] = 128;
                        data[idx + 1] = 128;
                        data[idx + 2] = 128;
                        data[idx + 3] = 0;
                    }
                    else
                    {
                        // Rich crimson matching weapon blood under DecalModulate (2 * SRC * DST):
                        // high R keeps bright red even on dark cloth/metal while low G/B saturates blood hue.
                        data[idx + 0] = static_cast<unsigned char>(std::lround(156.f - 54.f * pool));
                        data[idx + 1] = static_cast<unsigned char>(std::lround(7.f - 6.f * pool));
                        data[idx + 2] = static_cast<unsigned char>(std::lround(6.f - 5.f * pool));
                        data[idx + 3] = static_cast<unsigned char>(std::lround(alpha * 255.f));
                    }
                }
            }
            mWipeSmearImage = image;
        }
        if (!mWipeSmearState)
            mWipeSmearState = createState(mWipeSmearImage, DecalSurface::Weapon);
        return mWipeSmearState;
    }

    const std::array<osg::ref_ptr<osg::StateSet>, 4>& BrutalBlood::woundStates()
    {
        if (!mWoundStates)
        {
            constexpr std::array<std::string_view, 4> styles{ "slash", "small", "big", "tiny" };
            auto& states = mWoundStates.emplace();
            if (mResourceSystem && mResourceSystem->getVFS() && mResourceSystem->getImageManager())
            {
                for (std::size_t i = 0; i < styles.size(); ++i)
                {
                    const VFS::Path::Normalized path(
                        std::string("textures/brutal_dm/model_blood_") + std::string(styles[i]) + ".png");
                    if (mResourceSystem->getVFS()->exists(path))
                        states[i] = createState(
                            mResourceSystem->getImageManager()->getImage(path), DecalSurface::Wound);
                }
            }
        }
        return *mWoundStates;
    }

    osg::StateSet* BrutalBlood::state(unsigned style, DecalSurface surface)
    {
        if (!hasStyle(style))
            return nullptr;
        auto& entry = mStates[{ surface, style }];
        if (!entry)
        {
            const auto image = mResourceSystem->getImageManager()->getImage(VFS::Path::Normalized(texturePath(style)));
            entry = createState(image, surface);
        }
        return entry;
    }

    double BrutalBlood::now() const
    {
        const auto stamp = MWBase::Environment::get().getWorld()->getTimeStamp();
        return double(stamp.getDay()) * 24. + double(stamp.getHour());
    }

    bool BrutalBlood::rainReachesActor(const MWWorld::Ptr& actor)
    {
        if (!mAccess.rainReaches)
            return false;
        const auto world = MWBase::Environment::get().getWorld();
        const float height = world->getHalfExtents(actor).z() * 2.f * Constants::TorsoHeight;
        ++mRainActorChecks;
        return mAccess.rainReaches(actor.getRefData().getPosition().asVec3() + osg::Z_AXIS * height);
    }

    float BrutalBlood::markFade(double age, double wash)
    {
        // Water thins even fresh stains from the start. Natural fading only
        // takes over in the last six hours of a mark's lifetime.
        const double ageFade = (age + wash - 18.) / (WeaponLifetimeHours - 18.);
        return smooth(float(std::max(ageFade, wash / WeaponLifetimeHours)));
    }

    float BrutalBlood::markDry(double age)
    {
        // Wet for a few minutes, dark and dry after a few hours.
        return smooth(float((age - DryStartHours) / DryDurationHours));
    }

    BrutalBlood::ItemBlood* BrutalBlood::item(ESM::RefNum key)
    {
        if (!key.isSet())
            return nullptr;
        auto found = mItems.find(key);
        return found == mItems.end() ? nullptr : &found->second;
    }

    BrutalBlood::ItemBlood& BrutalBlood::createItem(ESM::RefNum key)
    {
        auto [it, inserted] = mItems.try_emplace(key);
        if (inserted && mItems.size() > MaxSavedItems)
        {
            auto victim = mItems.end();
            for (auto candidate = mItems.begin(); candidate != mItems.end(); ++candidate)
            {
                if (candidate == it)
                    continue;
                if (candidate->second.marks.empty() && candidate->second.dripUntil < mRealTime)
                {
                    victim = candidate;
                    break;
                }
                if (victim == mItems.end() || candidate->second.revision < victim->second.revision)
                    victim = candidate;
            }
            if (victim != mItems.end())
                mItems.erase(victim);
        }
        return it->second;
    }

    bool BrutalBlood::isBloody(ESM::RefNum key) const
    {
        if (!key.isSet())
            return false;
        const auto found = mItems.find(key);
        return found != mItems.end() && !found->second.marks.empty();
    }

    void BrutalBlood::clearItem(ESM::RefNum key)
    {
        auto found = mItems.find(key);
        if (found == mItems.end())
            return;
        // Keep an empty entry with a new revision, so visible smears are removed.
        found->second.marks.clear();
        found->second.dripUntil = 0;
        found->second.revision = nextRevision();
    }

    void BrutalBlood::addWear(ItemBlood& blood, double hours)
    {
        if (hours <= 0.)
            return;
        for (auto& mark : blood.marks)
            mark.wash += hours;
        if (std::erase_if(blood.marks, [](const WeaponMark& mark) { return mark.wash >= WeaponLifetimeHours; }))
            blood.revision = nextRevision();
    }

    std::uint32_t BrutalBlood::random()
    {
        mRandom ^= mRandom << 13;
        mRandom ^= mRandom >> 17;
        mRandom ^= mRandom << 5;
        return mRandom;
    }

    void BrutalBlood::addSplat(Splat splat)
    {
        const Mark group = budgetGroup(splat.mark);
        const auto sameGroup = [group](const Splat& other) { return budgetGroup(other.mark) == group; };
        if (std::cmp_greater_equal(std::ranges::count_if(mSplats, sameGroup), markLimit(group)))
        {
            const auto oldest = std::ranges::find_if(mSplats, sameGroup);
            removeBuilt(oldest->id);
            mSplats.erase(oldest);
        }
        splat.id = mNextId++;
        if (splat.exposure == RainExposure::Unchecked)
            mHasUncheckedSplats = true;
        mSplats.push_back(std::move(splat));
        mNextScan = mRealTime;
    }

    void BrutalBlood::hit(const MWWorld::Ptr& victim, const MWWorld::Ptr& attacker, osg::Vec3f position,
        osg::Vec3f direction, Impact impact, bool power, bool lethal, float damage)
    {
        if (!worldBloodEnabled() || !mAccess.castStatic || !victim.isInCell() || !redBlood(victim))
            return;
        const auto world = MWBase::Environment::get().getWorld();
        const auto player = world->getPlayerPtr();
        const auto* cell = victim.getCell()->getCell();
        const auto actorPosition = victim.getRefData().getPosition().asVec3();
        if (!player.isInCell()
            || (player.getRefData().getPosition().asVec3() - actorPosition).length2() > BuildRange * BuildRange
            || cell->getWorldSpace() != player.getCell()->getCell()->getWorldSpace())
            return;
        if ((position - actorPosition).length2() > 400.f * 400.f)
            position = actorPosition + osg::Vec3f(0.f, 0.f, 50.f);
        if (world->isUnderwater(victim.getCell(), position))
            return;

        const auto& health = victim.getClass().getCreatureStats(victim).getHealth();
        const float severity = std::clamp(damage / std::max(1.f, health.getBase()) * 2.8f, 0.f, 1.f);
        const float scale = 1.f + .36f * severity + (power ? .34f : 0.f);
        Splat base;
        base.worldspace = cell->getWorldSpace().serializeText();
        base.exposure = initialExposure(*cell);
        base.mark = Mark::Spray;
        base.hour = now();
        base.opacity = .86f + .09f * severity + (power ? .04f : 0.f);

        osg::Vec3f away = attacker.isInCell() ? actorPosition - attacker.getRefData().getPosition().asVec3()
                                             : osg::Vec3f(0.f, 1.f, 0.f);
        away = planarDirection(away, osg::Z_AXIS);
        osg::Vec3f travel = away;
        if (direction.normalize() > 1e-3f)
            travel += direction * (impact == Impact::Slash ? .82f : .35f);
        travel = planarDirection(travel, osg::Z_AXIS);
        const auto right = travel ^ osg::Z_AXIS;
        const float fan = impact == Impact::Slash ? .87f : impact == Impact::Puncture ? .19f : .49f;
        const float footSize = (impact == Impact::Puncture ? 17.f : 24.f) + random01() * 12.f;
        spray(base, position, travel * .15f - osg::Z_AXIS, 320.f, footSize * scale);

        const int rays = power ? 3 : impact == Impact::Puncture ? 1 : 2;
        for (int i = 0; i < rays; ++i)
        {
            const auto path = travel + right * ((2.f * random01() - 1.f) * fan)
                - osg::Z_AXIS * (.04f + (i == 0 ? .23f : .75f) * random01());
            const float range = impact == Impact::Puncture ? 170.f : 245.f;
            const float size = (i == 0 ? 23.f + 18.f * random01() : 13.f + 15.f * random01()) * scale;
            spray(base, position, path, range * scale, size);
        }
        if (lethal)
            startPool(victim, position, 83.f + 31.f * severity + (power ? 27.f : 0.f) + 16.f * random01());
    }

    void BrutalBlood::drip(const MWWorld::Ptr& actor, const osg::Vec3f& tip)
    {
        if (!worldBloodEnabled() || !mAccess.castStatic || !actor.isInCell() || random01() >= .3f
            || MWBase::Environment::get().getWorld()->isUnderwater(actor.getCell(), tip))
            return;
        const auto* cell = actor.getCell()->getCell();
        Splat base;
        base.mark = Mark::Spray;
        base.worldspace = cell->getWorldSpace().serializeText();
        base.exposure = initialExposure(*cell);
        base.hour = now();
        base.opacity = .89f;
        spray(base, tip, -osg::Z_AXIS, 220.f, 6.f + 6.f * random01());
    }

    void BrutalBlood::spray(
        const Splat& base, const osg::Vec3f& origin, osg::Vec3f direction, float range, float size)
    {
        if (direction.normalize() < 1e-3f)
            return;
        ++mThrown;
        const auto surface = mAccess.castStatic(origin, origin + direction * range);
        if (!surface)
            return;
        Splat splat = base;
        splat.position = surface->position;
        splat.normal = surface->normal;
        splat.porous = surface->porous;
        splat.tangent = planarDirection(direction, splat.normal);
        const float incidence = std::clamp(std::abs(direction * splat.normal), 0.f, 1.f);
        const float stretch = 1.f + 1.9f * (1.f - incidence) * (1.f - incidence);
        splat.width = size * stretch;
        splat.height = size * (.85f + .28f * random01());
        splat.seed = random();
        ++mLanded;
        addSplat(std::move(splat));
    }

    void BrutalBlood::startPool(const MWWorld::Ptr& actor, const osg::Vec3f& wound, float width)
    {
        const auto id = actor.getCellRef().getRefNum();
        if (!id.isSet() || mPoolSources.size() >= MaxPools)
            return;
        const auto* animation = MWBase::Environment::get().getWorld()->getAnimation(actor);
        PoolSource source;
        source.width = width;
        source.expires = mRealTime + PoolSourceSeconds;
        if (animation)
        {
            float nearest = std::numeric_limits<float>::max();
            for (const auto* bone : { "Bip01 Head", "Bip01 Spine1", "Bip01 Spine2", "Bip01 Pelvis",
                     "Bip01 L UpperArm", "Bip01 R UpperArm", "Bip01 L Thigh", "Bip01 R Thigh" })
            {
                const auto matrix = animation->getBoneWorldMatrix(bone);
                if (!matrix)
                    continue;
                const float distance = (wound - matrix->getTrans()).length2();
                if (distance >= nearest)
                    continue;
                nearest = distance;
                source.bone = bone;
                source.offset = wound * osg::Matrixf::inverse(*matrix);
            }
        }
        mPoolSources[{ id, BloodPoolOutlet::Impact }] = std::move(source);
    }

    void BrutalBlood::queueCutPool(const MWWorld::Ptr& actor, BloodPoolOutlet outlet)
    {
        if (!worldBloodEnabled() || !actor.isInCell() || !redBlood(actor) || mPoolSources.size() >= MaxPools)
            return;
        const auto id = actor.getCellRef().getRefNum();
        if (!id.isSet())
            return;
        PoolSource source;
        source.expires = mRealTime + CutPoolSourceSeconds;
        mPoolSources.try_emplace(std::make_pair(id, outlet), std::move(source));
    }

    void BrutalBlood::updatePools(const osg::Vec3f& player, const std::string& worldspace)
    {
        const auto& env = MWBase::Environment::get();
        const auto world = env.getWorld();
        const auto placePool = [&](const auto& key, PoolSource& source) {
            if (source.expires < mRealTime)
                return true;
            const auto [id, outlet] = key;
            const auto actor = env.getWorldModel()->getPtr(id);
            if (!actor.isInCell() || !actor.getRefData().getBaseNode())
                return false;
            const auto& stats = actor.getClass().getCreatureStats(actor);
            if (!stats.isDead())
                return true;
            const auto* cell = actor.getCell()->getCell();
            const auto center = actor.getRefData().getPosition().asVec3();
            if (cell->getWorldSpace().serializeText() != worldspace || (center - player).length2() > BuildRange * BuildRange)
                return false;
            const auto* animation = world->getAnimation(actor);
            const bool cut = outlet != BloodPoolOutlet::Impact;
            auto wound = center + osg::Vec3f(0.f, 0.f, 15.f);
            float width = source.width;
            if (cut)
            {
                const auto* actorAnim = dynamic_cast<const ActorAnimation*>(animation);
                const auto point = actorAnim ? actorAnim->getCutPoolPoint(outlet) : std::nullopt;
                if (!point)
                {
                    source.stableSince = -1.f;
                    return false;
                }
                wound = point->position;
                width = std::clamp(48.f + 2.8f * point->radius, 54.f, 116.f);
                // Each exposed surface follows its own fragment. Opposing fragment velocities can cancel in the
                // whole ragdoll average, so wait for this centre to stay in place before projecting onto the ground.
                if (source.stableSince < 0.f || (wound - source.stablePosition).length2() > 3.f * 3.f)
                {
                    source.stableSince = mRealTime;
                    source.stablePosition = wound;
                }
                if (mRealTime - source.stableSince < .32f)
                    return false;
            }
            else
            {
                const auto dynamics = world->getNpcRagdollDynamics(actor);
                const bool atRest = dynamics.size() >= 2 ? dynamics[1].length2() < 27.f * 27.f
                                                        : stats.isDeathAnimationFinished();
                if (!atRest)
                {
                    source.stableSince = -1.f;
                    return false;
                }
                if (animation && !source.bone.empty())
                    if (const auto matrix = animation->getBoneWorldMatrix(source.bone))
                        wound = source.offset * *matrix;
            }
            const auto surface = mAccess.castStatic(wound + osg::Vec3f(0.f, 0.f, cut ? 4.f : 12.f),
                wound - osg::Vec3f(0.f, 0.f, cut ? 66.f : 44.f));
            if (!surface || surface->normal.z() < .68f)
            {
                source.stableSince = -1.f;
                return false;
            }
            if (world->isUnderwater(actor.getCell(), surface->position))
                return true;
            if (source.stableSince < 0.f)
                source.stableSince = mRealTime;
            if (mRealTime - source.stableSince < .20f)
                return false;

            Splat splat;
            splat.mark = Mark::Pool;
            splat.worldspace = worldspace;
            splat.exposure = initialExposure(*cell);
            splat.porous = surface->porous;
            splat.position = surface->position;
            splat.normal = surface->normal;
            const float angle = random01() * 6.2831853f;
            const auto direction = splat.normal.z() < .965f ? -osg::Z_AXIS
                : osg::Vec3f(std::cos(angle), std::sin(angle), 0.f);
            splat.tangent = planarDirection(direction, splat.normal);
            splat.width = width;
            splat.height = width * (.69f + .21f * random01());
            splat.hour = now();
            splat.started = mRealTime;
            splat.seed = random();
            splat.opacity = .99f;
            addSplat(std::move(splat));
            return true;
        };
        for (auto it = mPoolSources.begin(); it != mPoolSources.end();)
            if (placePool(it->first, it->second))
                it = mPoolSources.erase(it);
            else
                ++it;
    }

    float BrutalBlood::poolScale(const Splat& splat, double hour) const
    {
        if (hour - splat.hour >= PoolWetHours)
            return 1.f;
        return .24f + .76f * smooth((mRealTime - splat.started) / PoolGrowthSeconds);
    }

    void BrutalBlood::queueStep(const MWWorld::Ptr& actor, bool left)
    {
        if (!worldBloodEnabled() || !actor.isInCell() || !actor.getClass().isNpc()
            || mSteps.size() >= MaxQueuedSteps)
            return;
        const auto id = actor.getCellRef().getRefNum();
        if (!id.isSet())
            return;
        if (!mShoes.contains(id))
        {
            const auto root = actor.getRefData().getPosition().asVec3();
            const auto worldspace = actor.getCell()->getCell()->getWorldSpace().serializeText();
            const bool nearbyPool = std::ranges::any_of(mSplats, [&](const Splat& splat) {
                return splat.mark == Mark::Pool && splat.worldspace == worldspace
                    && (splat.position - root).length2() < 160.f * 160.f;
            });
            if (!nearbyPool)
                return;
        }
        mSteps.push_back({ id, left });
    }

    void BrutalBlood::updateShoes(double hour)
    {
        const auto& env = MWBase::Environment::get();
        const auto world = env.getWorld();
        std::erase_if(mShoes, [&](const auto& entry) {
            const bool dry = std::ranges::all_of(entry.second, [&](const Sole& sole) {
                return sole.blood < .13f || sole.driesAt <= mRealTime || hour - sole.stainedHour > SoleWetHours;
            });
            if (dry)
                return true;
            const auto actor = env.getWorldModel()->getPtr(entry.first);
            return actor.isInCell() && actor.getRefData().getBaseNode()
                && (world->isSwimming(actor) || world->isUnderwater(
                    actor.getCell(), actor.getRefData().getPosition().asVec3() + osg::Vec3f(0.f, 0.f, 3.f)));
        });
    }

    float BrutalBlood::poolContact(const Surface& surface, const osg::Vec3f& forward, float size,
        const std::string& worldspace, double hour) const
    {
        float best = 0.f;
        for (const auto& pool : mSplats)
        {
            if (pool.mark != Mark::Pool || pool.worldspace != worldspace
                || hour - pool.hour >= PoolWetHours || pool.wash >= .22
                || pool.normal * surface.normal < .83f || !mBuilt.contains(pool.id))
                continue;
            const auto delta = surface.position - pool.position;
            if (std::abs(delta * pool.normal) > 3.5f || delta.length2() > pool.width * pool.width)
                continue;
            const float grown = poolScale(pool, hour);
            const auto across = pool.normal ^ pool.tangent;
            const auto mask = poolMask(maskSeed(pool.seed, pool.mark), pool.porous);
            float coverage = 0.f;
            for (float foot : { -.29f, 0.f, .29f })
            {
                const auto contact = delta + forward * (foot * size);
                const float x = 2.f * (contact * pool.tangent) / (pool.width * grown);
                const float y = 2.f * (contact * across) / (pool.height * grown);
                coverage += mask.coverage(x, y) / 3.f;
            }
            if (coverage <= .18f || coverage <= best)
                continue;
            // A puddle projected on a shared plane cannot transfer through a wall.
            const auto obstruction = mAccess.castStatic(pool.position + pool.normal * 4.f,
                surface.position + surface.normal * 4.f);
            if (!obstruction)
                best = coverage;
        }
        return best;
    }

    void BrutalBlood::plantFoot(const MWWorld::Ptr& actor, bool left, double hour)
    {
        const auto world = MWBase::Environment::get().getWorld();
        if (!actor.isInCell() || !actor.getRefData().getBaseNode() || !actor.getClass().isNpc()
            || actor.getClass().getCreatureStats(actor).isDead() || !world->isOnGround(actor)
            || world->isSwimming(actor) || world->isFlying(actor) || world->isWalkingOnWater(actor))
            return;
        const auto& position = actor.getRefData().getPosition();
        const auto root = position.asVec3();
        const auto* cell = actor.getCell()->getCell();
        if (world->isUnderwater(actor.getCell(), root + osg::Vec3f(0.f, 0.f, 3.f)))
            return;
        const float scale = std::clamp(world->getHalfExtents(actor, true).z() / 64.f, .54f, 1.55f);
        const float size = 27.f * scale;
        const float yaw = position.rot[2];
        osg::Vec3f forward(std::sin(yaw), std::cos(yaw), 0.f);
        osg::Vec3f foot = root + (forward ^ osg::Z_AXIS) * (scale * (left ? -9.f : 9.f));
        const auto* animation = world->getAnimation(actor);
        if (const auto* npc = dynamic_cast<const NpcAnimation*>(animation))
            if (const auto* body = npc->getBodyAwarenessAnimation())
                animation = body;
        if (animation)
        {
            const auto ankle = animation->getBoneWorldMatrix(left ? "Bip01 L Foot" : "Bip01 R Foot");
            if (ankle && (ankle->getTrans() - root).length2() < 62.f * 62.f * scale * scale)
            {
                foot = ankle->getTrans();
                if (const auto toe = animation->getBoneWorldMatrix(left ? "Bip01 L Toe0" : "Bip01 R Toe0"))
                {
                    osg::Vec3f axis = toe->getTrans() - foot;
                    axis.z() = 0.f;
                    if (axis.normalize() > 1.f)
                        forward = axis;
                }
            }
        }
        foot += forward * (4.f * scale);
        // The planted ankle in the render rig can sit above the physics support on uneven terrain.
        // Take horizontal placement from the rig and bracket the ground from the actor's base height.
        const osg::Vec3f upper(foot.x(), foot.y(), std::max(root.z(), foot.z()) + 9.f);
        const osg::Vec3f lower(foot.x(), foot.y(), root.z() - (14.f + 32.f * scale));
        const auto surface = mAccess.castStatic(upper, lower);
        if (!surface || surface->normal.z() < .68f || world->isUnderwater(actor.getCell(), surface->position))
            return;
        forward = planarDirection(forward, surface->normal);
        const auto worldspace = cell->getWorldSpace().serializeText();
        const float contact = poolContact(*surface, forward, size, worldspace, hour);
        const auto id = actor.getCellRef().getRefNum();
        auto found = mShoes.find(id);
        if (found == mShoes.end())
        {
            if (contact <= 0.f || mShoes.size() >= MaxShoeOwners)
                return;
            found = mShoes.try_emplace(id).first;
        }
        auto& sole = found->second[left ? 0 : 1];
        const auto displacement = surface->position - sole.lastPosition;
        if (mRealTime - sole.lastContact < .22f
            || (mRealTime - sole.lastContact < .8f && displacement.length2() < size * size * .08f))
            return;
        sole.lastPosition = surface->position;
        sole.lastContact = mRealTime;
        if (contact > 0.f)
        {
            sole.blood = std::max(sole.blood, .32f + .68f * contact);
            sole.driesAt = mRealTime + SoleDrySeconds;
            sole.stainedHour = hour;
            return;
        }
        const float remaining = std::clamp((sole.driesAt - mRealTime) / SoleDrySeconds, 0.f, 1.f);
        const float opacity = sole.blood * std::sqrt(remaining);
        if (opacity < .13f || hour - sole.stainedHour > SoleWetHours)
            return;

        const auto& inventory = actor.getClass().getInventoryStore(actor);
        const auto boot = inventory.getSlot(MWWorld::InventoryStore::Slot_Boots);
        Splat print;
        print.mark = Mark::Footprint;
        print.worldspace = worldspace;
        print.exposure = initialExposure(*cell);
        print.porous = surface->porous;
        print.position = surface->position;
        print.normal = surface->normal;
        print.tangent = forward;
        print.width = size;
        print.height = size * .52f;
        print.opacity = opacity;
        print.hour = hour;
        print.style = boot == inventory.end() ? BareFoot
            : boot->getType() == ESM::Armor::sRecordId ? ArmouredBoot : Shoe;
        print.seed = (random() & ~1u) | std::uint32_t(left);
        addSplat(std::move(print));
        sole.blood *= .64f;
    }

    void BrutalBlood::buildSplat(const Splat& splat)
    {
        if (!mAccess.collectStatic)
            return;
        if (splat.mark == Mark::Imported && !hasStyle(splat.style))
        {
            mRetryAt[splat.id] = std::numeric_limits<float>::max();
            return;
        }
        if (splat.mark != Mark::Imported && !mResourceSystem)
        {
            mRetryAt[splat.id] = std::numeric_limits<float>::max();
            return;
        }
        const auto start = std::chrono::steady_clock::now();
        struct Timer
        {
            std::chrono::steady_clock::time_point start;
            double& slowest;
            ~Timer()
            {
                slowest = std::max(slowest,
                    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count());
            }
        } timer{ start, mSlowestBuildMs };
        std::vector<osg::Vec3d> positions;
        std::vector<std::array<unsigned, 3>> triangles;
        // Wall collision can be several inches behind its visible trim or stonework.
        const bool wall = splat.mark == Mark::Spray && std::abs(splat.normal.z()) < .45f;
        const float snap = wall ? 30.f : 8.f;
        mAccess.collectStatic(splat.position, .5f * std::hypot(splat.width, splat.height) + snap, positions, triangles);
        if (triangles.empty())
        {
            mRetryAt[splat.id] = mRealTime + 1.f;
            return;
        }
        std::vector<SceneUtil::DecalProjector::Triangle> projected(triangles.begin(), triangles.end());
        const double depth = splat.mark == Mark::Footprint ? 2.5 : wall ? 8.0 : 6.0;
        const auto result = SceneUtil::DecalProjector::project(positions, projected,
            osg::Vec3d(splat.position + splat.normal), osg::Vec3d(splat.normal), osg::Vec3d(splat.tangent),
            splat.width, splat.height, depth, snap);
        if (result.vertices.empty())
        {
            // The surface is there but did not take a decal: never retry.
            mRetryAt[splat.id] = std::numeric_limits<float>::max();
            return;
        }
        mRetryAt.erase(splat.id);
        osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
        osg::ref_ptr<osg::Vec2Array> uvs = new osg::Vec2Array;
        vertices->reserve(result.vertices.size());
        uvs->reserve(result.vertices.size());
        const osg::Vec3d origin(splat.position);
        for (const auto& anchor : result.vertices)
        {
            osg::Vec3d p;
            for (unsigned k = 0; k < 3; ++k)
                p += positions[anchor.indices[k]] * anchor.weights[k];
            vertices->push_back(osg::Vec3f(p - origin));
            uvs->push_back(anchor.uv);
        }
        osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry;
        geometry->setUseDisplayList(false);
        geometry->setUseVertexBufferObjects(true);
        geometry->setVertexArray(vertices);
        geometry->setTexCoordArray(0, uvs, osg::Array::BIND_PER_VERTEX);
        geometry->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, vertices->size()));
        geometry->setCullingActive(true);
        // The material goes on before the mesh enters the scene: never a plain white quad.
        const double hour = now();
        Built built;
        built.parameters = mSplatClock->parameters(splat);
        osg::ref_ptr<osg::StateSet> look;
        if (splat.mark == Mark::Imported)
            look = state(splat.style, DecalSurface::World);
        else
        {
            // Sixteen deterministic masks per surface/style replace one texture
            // per stamp. Opacity and ageing are carried by the batched vertices.
            const auto key = maskKey(splat);
            auto it = mProceduralLooks.find(key);
            const auto flags = osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE | osg::StateAttribute::PROTECTED;
            if (it == mProceduralLooks.end() || !it->second)
            {
                Splat mask = splat;
                mask.seed = maskSeed(splat.seed, splat.mark);
                mask.opacity = splat.mark == Mark::Footprint ? footprintAmount(splat.opacity) / 4.f : 1.f;
                const auto image = makeMask(mask);
                if (!mProceduralState)
                    mProceduralState = createState(image, DecalSurface::World);
                if (mProceduralState)
                {
                    osg::ref_ptr<osg::StateSet> created = new osg::StateSet(*mProceduralState, osg::CopyOp::SHALLOW_COPY);
                    created->setTextureAttributeAndModes(0, decalTexture(*mResourceSystem, image), flags);
                    it = mProceduralLooks.insert_or_assign(key, std::move(created)).first;
                }
            }
            if (it != mProceduralLooks.end())
                look = it->second;
            if (splat.mark == Mark::Pool && poolScale(splat, hour) < 1.f)
            {
                // Keep changing UV scale out of the immutable static batches, but
                // publish immutable STATIC StateSet replacements so DrawThreadPerContext
                // never blocks MainThread at TransparentBin endDynamicDrawBlock.
                built.growth = new osg::Uniform("bloodScale", poolScale(splat, hour));
                built.growth->setDataVariance(osg::Object::STATIC);
                osg::ref_ptr<osg::Vec4Array> parameters = new osg::Vec4Array;
                parameters->assign(vertices->size(), built.parameters);
                geometry->setTexCoordArray(1, parameters, osg::Array::BIND_PER_VERTEX);
            }
        }
        if (!look)
        {
            mRetryAt[splat.id] = std::numeric_limits<float>::max();
            return;
        }
        osg::ref_ptr<osg::MatrixTransform> transform = new osg::MatrixTransform(osg::Matrix::translate(origin));
        transform->setNodeMask(Mask_Effect);
        transform->setStateSet(look);
        transform->addChild(geometry);
        removeBuilt(splat.id);
        built.node = transform;
        built.look = look;
        if (built.growth)
        {
            osg::ref_ptr<osg::StateSet> growing = new osg::StateSet(*look, osg::CopyOp::SHALLOW_COPY);
            growing->setDataVariance(osg::Object::STATIC);
            growing->addUniform(built.growth,
                osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE | osg::StateAttribute::PROTECTED);
            transform->setStateSet(growing);
            mSplatRoot->addChild(transform);
        }
        else
        {
            markBucketDirty(built.node.get());
            mSplatBatchesDirty = true;
        }
        mBuilt.emplace(splat.id, std::move(built));
        ++mBuiltCount;
    }

    void BrutalBlood::markBucketDirty(const osg::Node* node)
    {
        if (!node)
            return;
        mBucketCache.dirty.insert(splatBucket(node));
    }

    void BrutalBlood::rebuildSplatBatches()
    {
        if (!mSplatBatchesDirty) return;
        // Immutable replacements keep the draw thread's previous VBOs alive.
        // Spatial cells retain useful culling and precision in large exteriors.
        // Overlapping splats sharing a StateSet are split into separate layers so
        // each layer's multiply + fog-restore passes run atomically per pixel.
        auto& cache = mBucketCache;
        const bool fullRebuild = cache.rebuildAll || !mSplatBatches;
        if (fullRebuild)
        {
            cache.buckets.clear();
            cache.dirty.clear();
        }
        else if (cache.dirty.empty())
        {
            mSplatBatchesDirty = false;
            return;
        }
        struct Batch
        {
            osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry;
            osg::ref_ptr<osg::Vec3Array> positions = new osg::Vec3Array;
            osg::ref_ptr<osg::Vec2Array> uvs = new osg::Vec2Array;
            osg::ref_ptr<osg::Vec4Array> parameters = new osg::Vec4Array;
            std::vector<osg::BoundingBoxf> bounds;
            osg::Vec3f origin;
            osg::ref_ptr<osg::StateSet> state;
        };
        std::map<BucketKey, std::map<osg::StateSet*, std::vector<Batch>>> rebuilt;
        for (const auto& [id, built] : mBuilt)
        {
            if (built.growth || !built.node)
                continue;
            const BucketKey bucket = splatBucket(built.node.get());
            if (!fullRebuild && !cache.dirty.contains(bucket))
                continue;
            const auto* node = static_cast<const osg::MatrixTransform*>(built.node.get());
            const auto* source = static_cast<const osg::Geometry*>(node->getChild(0));
            const auto& positions = *static_cast<const osg::Vec3Array*>(source->getVertexArray());
            const auto& uvs = *static_cast<const osg::Vec2Array*>(source->getTexCoordArray(0));
            const auto origin = node->getMatrix().getTrans();
            const auto [x, y, z] = bucket;
            osg::BoundingBoxf splatBounds;
            for (const auto& p : positions)
                splatBounds.expandBy(p + osg::Vec3f(origin));
            const osg::Vec3f pad(2.f, 2.f, 2.f);
            splatBounds._min -= pad;
            splatBounds._max += pad;
            auto* state = built.node->getStateSet();
            auto& layers = rebuilt[bucket][state];
            Batch* target = nullptr;
            for (auto& layer : layers)
            {
                const bool overlaps = std::ranges::any_of(
                    layer.bounds, [&](const osg::BoundingBoxf& other) { return other.intersects(splatBounds); });
                if (!overlaps)
                {
                    target = &layer;
                    break;
                }
            }
            if (!target)
            {
                target = &layers.emplace_back();
                target->origin.set(x * 1024.f, y * 1024.f, z * 1024.f);
                target->state = state;
            }
            target->bounds.push_back(splatBounds);
            for (std::size_t i = 0; i < positions.size(); ++i)
            {
                target->positions->push_back(positions[i] + osg::Vec3f(origin) - target->origin);
                target->uvs->push_back(uvs[i]);
                target->parameters->push_back(built.parameters);
            }
        }
        const auto buildBucketNodes = [](std::map<osg::StateSet*, std::vector<Batch>>& stateBatches) {
            std::vector<osg::ref_ptr<osg::MatrixTransform>> nodes;
            for (auto& [_, layers] : stateBatches)
                for (auto& batch : layers)
                {
                    auto& geometry = batch.geometry;
                    geometry->setUseDisplayList(false);
                    geometry->setUseVertexBufferObjects(true);
                    geometry->setVertexArray(batch.positions);
                    geometry->setTexCoordArray(0, batch.uvs, osg::Array::BIND_PER_VERTEX);
                    geometry->setTexCoordArray(1, batch.parameters, osg::Array::BIND_PER_VERTEX);
                    geometry->setStateSet(batch.state);
                    geometry->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, batch.positions->size()));
                    osg::ref_ptr<osg::MatrixTransform> node
                        = new osg::MatrixTransform(osg::Matrix::translate(batch.origin));
                    node->addChild(geometry);
                    nodes.push_back(std::move(node));
                }
            return nodes;
        };
        if (fullRebuild)
        {
            for (auto& [bucket, stateBatches] : rebuilt)
                cache.buckets.emplace(bucket, buildBucketNodes(stateBatches));
        }
        else
        {
            for (const auto& bucket : cache.dirty)
            {
                if (auto prev = cache.buckets.find(bucket); prev != cache.buckets.end())
                {
                    for (auto& oldNode : prev->second)
                        mDeferredDrops[mDeferredDropSlot].emplace_back(std::move(oldNode));
                    cache.buckets.erase(prev);
                }
                if (auto next = rebuilt.find(bucket); next != rebuilt.end())
                    cache.buckets.emplace(bucket, buildBucketNodes(next->second));
            }
        }
        cache.dirty.clear();
        cache.rebuildAll = false;

        osg::ref_ptr<osg::Group> root = new osg::Group;
        for (const auto& [_, nodes] : cache.buckets)
            for (const auto& node : nodes)
                root->addChild(node);
        root->setNodeMask(Mask_Effect);
        if (mSplatBatches)
        {
            mDeferredDrops[mDeferredDropSlot].emplace_back(mSplatBatches);
            mSplatRoot->replaceChild(mSplatBatches, root);
        }
        else
            mSplatRoot->addChild(root);
        mSplatBatches = root;
        mSplatBatchesDirty = false;
        ++mSplatBatchBuilds;
    }

    void BrutalBlood::removeBuilt(std::uint32_t id)
    {
        auto found = mBuilt.find(id);
        if (found != mBuilt.end())
        {
            if (found->second.growth)
            {
                if (found->second.node)
                {
                    if (osg::StateSet* prev = found->second.node->getStateSet())
                        mDeferredDrops[mDeferredDropSlot].emplace_back(prev);
                    mDeferredDrops[mDeferredDropSlot].emplace_back(found->second.node);
                    mSplatRoot->removeChild(found->second.node);
                }
            }
            else
            {
                markBucketDirty(found->second.node.get());
                mSplatBatchesDirty = true;
            }
            mBuilt.erase(found);
        }
        mRetryAt.erase(id);
    }

    void BrutalBlood::unloadSplats()
    {
        for (const auto& [_, built] : mBuilt)
        {
            if (built.growth && built.node)
            {
                if (osg::StateSet* prev = built.node->getStateSet())
                    mDeferredDrops[mDeferredDropSlot].emplace_back(prev);
                mDeferredDrops[mDeferredDropSlot].emplace_back(built.node);
            }
        }
        if (mSplatBatches)
            mDeferredDrops[mDeferredDropSlot].emplace_back(mSplatBatches);
        mBucketCache.buckets.clear();
        mBucketCache.dirty.clear();
        mBucketCache.rebuildAll = true;
        mSplatRoot->removeChildren(0, mSplatRoot->getNumChildren());
        mSplatBatches = nullptr;
        mSplatBatchesDirty = false;
        mBuilt.clear();
        mRetryAt.clear();
    }

    void BrutalBlood::clear()
    {
        unloadSplats();
        mSplats.clear();
        mHasUncheckedSplats = false;
        mItems.clear();
        mPoolSources.clear();
        mShoes.clear();
        mSteps.clear();
        mNextScan = mNextContactScan = mNextItemPrune = mRealTime;
        mLastHour = -1;
        mElapsedHours = 0.;
    }

    void BrutalBlood::invalidateStateCaches()
    {
        mPrewarmDraw.reset();
        mPrewarmTransform = nullptr;
        mPrewarmAttempted = false;
        mPrewarmCompleted = false;
        unloadSplats();
        auto& drops = mDeferredDrops[mDeferredDropSlot];
        for (auto& [key, stateSet] : mStates)
            if (stateSet)
                drops.emplace_back(std::move(stateSet));
        mStates.clear();
        if (mWipeSmearState)
            drops.emplace_back(std::move(mWipeSmearState));
        for (auto& [key, stateSet] : mProceduralLooks)
            if (stateSet)
                drops.emplace_back(std::move(stateSet));
        mProceduralLooks.clear();
        if (mProceduralState)
        {
            drops.emplace_back(std::move(mProceduralState));
            mProceduralState = nullptr;
        }
        if (mCutRimState)
        {
            drops.emplace_back(std::move(mCutRimState));
            mCutRimState = nullptr;
        }
        if (mWoundStates)
        {
            for (auto& stateSet : *mWoundStates)
                if (stateSet)
                    drops.emplace_back(std::move(stateSet));
            mWoundStates.reset();
        }
        for (auto& [key, blood] : mItems)
            blood.revision = nextRevision();
        ++mStateCacheGeneration;
        mNextScan = 0.f;
    }

    void BrutalBlood::updatePoolGrowth(const Splat& splat, double hour)
    {
        if (splat.mark != Mark::Pool)
            return;
        const auto found = mBuilt.find(splat.id);
        if (found == mBuilt.end() || !found->second.growth)
            return;
        auto& built = found->second;
        const float scale = poolScale(splat, hour);
        if (scale >= 1.f)
        {
            if (osg::StateSet* prev = built.node->getStateSet())
                mDeferredDrops[mDeferredDropSlot].emplace_back(prev);
            mDeferredDrops[mDeferredDropSlot].emplace_back(built.node);
            mSplatRoot->removeChild(built.node);
            built.node->setStateSet(built.look);
            built.growth = nullptr;
            markBucketDirty(built.node.get());
            mSplatBatchesDirty = true;
            return;
        }
        float prevScale = 0.f;
        built.growth->get(prevScale);
        if (std::abs(scale - prevScale) >= 0.01f)
        {
            if (osg::StateSet* prev = built.node->getStateSet())
                mDeferredDrops[mDeferredDropSlot].emplace_back(prev);
            osg::ref_ptr<osg::Uniform> nextUniform = new osg::Uniform("bloodScale", scale);
            nextUniform->setDataVariance(osg::Object::STATIC);
            osg::ref_ptr<osg::StateSet> nextState = new osg::StateSet(*built.look, osg::CopyOp::SHALLOW_COPY);
            nextState->setDataVariance(osg::Object::STATIC);
            nextState->addUniform(nextUniform,
                osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE | osg::StateAttribute::PROTECTED);
            built.node->setStateSet(nextState);
            built.growth = nextUniform;
        }
    }

    void BrutalBlood::update(
        float dt, const osg::Vec3f& player, const std::string& worldspace, bool exterior, bool raining)
    {
        mDeferredDropSlot = (mDeferredDropSlot + 1) % mDeferredDrops.size();
        mDeferredDrops[mDeferredDropSlot].clear();
        mRealTime += dt;
        const double hour = now();
        const double elapsed = mLastHour < 0 ? 0. : std::clamp(hour - mLastHour, 0., 24. * 30.);
        mLastHour = hour;
        mElapsedHours = elapsed;

        // Weapon smears that are gone for good. Reload is cheap: drop them.
        if (elapsed >= 0.01 || mRealTime >= mNextItemPrune)
        {
            mNextItemPrune = mRealTime + .25f;
            for (auto it = mItems.begin(); it != mItems.end();)
            {
                auto& marks = it->second.marks;
                const auto before = marks.size();
                marks.erase(std::remove_if(marks.begin(), marks.end(),
                                [&](const WeaponMark& m) {
                                    return hour - m.hour + m.wash >= WeaponLifetimeHours;
                                }),
                    marks.end());
                if (marks.size() != before)
                    it->second.revision = nextRevision();
                // Rendered smears notice the missing entry and clear themselves.
                if (marks.empty() && it->second.dripUntil < mRealTime)
                    it = mItems.erase(it);
                else
                    ++it;
            }
        }

        const bool enabled = worldBloodEnabled();
        // Check each new exterior mark once, including marks from older saves.
        // Spread bursts over frames without losing rain from a time skip.
        constexpr unsigned MaxRainChecks = 4;
        unsigned checks = 0;
        const double rain = raining && exterior ? elapsed : 0.;
        if (exterior && (rain > 0. || mHasUncheckedSplats))
        {
            bool anyUnchecked = false;
            // Process newest-first to match buildSplat() so fresh nearby combat blood
            // is classified immediately instead of starving behind old splats.
            for (std::size_t i = mSplats.size(); i-- > 0;)
            {
                auto& splat = mSplats[i];
                if (splat.exposure == RainExposure::Unchecked && splat.worldspace == worldspace)
                {
                    // A miss outside the loaded scene says nothing about cover.
                    const auto retry = mRetryAt.find(splat.id);
                    const bool canProbe = retry == mRetryAt.end() || retry->second <= mRealTime;
                    if (mAccess.rainReaches && canProbe && checks < MaxRainChecks
                        && (splat.position - player).length2() <= BuildRange * BuildRange)
                    {
                        ++checks;
                        const bool surfaceLoaded = !mAccess.castStatic
                            || mAccess.castStatic(splat.position + splat.normal * 4.f,
                                splat.position - splat.normal * 16.f).has_value();
                        if (surfaceLoaded)
                        {
                            mRetryAt.erase(splat.id);
                            const bool open = mAccess.rainReaches(splat.position + splat.normal * 2.f);
                            splat.exposure = open ? RainExposure::Exposed : RainExposure::Sheltered;
                            if (open)
                                splat.wash += splat.pendingRain;
                            splat.pendingRain = 0.;
                        }
                        else
                        {
                            mRetryAt[splat.id] = mRealTime + 1.f;
                            if (rain > 0.)
                                splat.pendingRain = std::min(washHours(splat.mark), splat.pendingRain + rain);
                        }
                    }
                    else if (rain > 0.)
                        splat.pendingRain = std::min(washHours(splat.mark), splat.pendingRain + rain);
                }
                if (rain > 0. && splat.exposure == RainExposure::Exposed && splat.worldspace == worldspace)
                    splat.wash += rain;
                if (splat.wash >= washHours(splat.mark))
                {
                    removeBuilt(splat.id);
                    mSplats.erase(mSplats.begin() + static_cast<std::ptrdiff_t>(i));
                }
                else if (splat.exposure == RainExposure::Unchecked)
                    anyUnchecked = true;
            }
            mHasUncheckedSplats = anyUnchecked;
        }

        mRainSplatChecks += checks;
        mRainPeakSplatChecks = std::max(mRainPeakSplatChecks, checks);

        if (!enabled)
        {
            if (!mBuilt.empty())
                unloadSplats();
            mSteps.clear();
            return;
        }
        mSplatClock->advance(hour, rain, mBuilt.empty());
        if (mRealTime >= mNextContactScan)
        {
            mNextContactScan = mRealTime + .12f;
            updatePools(player, worldspace);
            updateShoes(hour);
        }
        if (!mSteps.empty())
        {
            const auto model = MWBase::Environment::get().getWorldModel();
            for (const auto& step : mSteps)
                plantFoot(model->getPtr(step.actor), step.left, hour);
            mSteps.clear();
        }
        for (const auto& splat : mSplats)
            updatePoolGrowth(splat, hour);

        if (mRealTime < mNextScan)
        {
            rebuildSplatBatches();
            return;
        }
        mNextScan = mRealTime + .12f;
        unsigned builds = 0;
        const auto start = std::chrono::steady_clock::now();
        for (auto it = mSplats.rbegin(); it != mSplats.rend(); ++it)
        {
            const auto& splat = *it;
            const float distance = (splat.position - player).length();
            auto built = mBuilt.find(splat.id);
            if (splat.worldspace != worldspace || distance > UnloadRange)
            {
                if (built != mBuilt.end())
                    removeBuilt(splat.id);
                continue;
            }
            if (built == mBuilt.end())
            {
                // The immutable wash rate needs a definitive shelter result.
                if (splat.exposure == RainExposure::Unchecked || distance > BuildRange || builds >= 2
                    || (builds > 0 && std::chrono::steady_clock::now() - start > std::chrono::milliseconds(2)))
                    continue;
                auto retry = mRetryAt.find(splat.id);
                if (retry != mRetryAt.end() && retry->second > mRealTime)
                    continue;
                buildSplat(splat);
                ++builds;
            }
        }
        rebuildSplatBatches();
    }

    void BrutalBlood::updatePrewarm(const osg::Vec3f& eye, const osg::Vec3f& forward, float nearClip)
    {
        if (!Settings::game().mBrutalEnabled
            || (!Settings::game().mBrutalBloodEffects && !Settings::game().mNpcBloodDecals))
            return;
        if (!mPrewarmAttempted)
        {
            mPrewarmAttempted = true;
            mPrewarmTransform = new osg::PositionAttitudeTransform;
            auto addQuad = [&](osg::StateSet* stateSet) {
                if (!stateSet)
                    return;
                osg::ref_ptr<osg::Geometry> quad
                    = osg::createTexturedQuadGeometry(osg::Vec3f(), osg::Vec3f(1, 0, 0), osg::Vec3f(0, 0, 1));
                quad->setStateSet(stateSet);
                mPrewarmTransform->addChild(quad);
            };
            addQuad(state(Style_World, DecalSurface::World));
            addQuad(weaponState(Style_Slash));
            const auto& wounds = woundStates();
            if (wounds[0])
                addQuad(wounds[0].get());
            if (Settings::game().mBrutalDismemberment)
                addQuad(cutRimState());
            if (mPrewarmTransform->getNumChildren() > 0 && mParent)
                mPrewarmDraw = ClippedRenderPrewarm::attach(mPrewarmTransform, mParent);
            else
                mPrewarmTransform = nullptr;
        }
        if (mPrewarmDraw && mPrewarmTransform)
        {
            mPrewarmTransform->setPosition(eye + forward * std::max(nearClip * 2.f, 4.f));
            if (mPrewarmDraw->update())
            {
                mPrewarmCompleted = mPrewarmDraw->drawn();
                mPrewarmTransform = nullptr;
            }
        }
    }

    std::string BrutalBlood::save() const
    {
        std::string encoded = "BWB4";
        // Reserve the encoded world sections before selecting variable-size weapon marks.
        for (const auto& s : mSplats)
        {
            if (!validSplat(s))
                continue;
            Writer world;
            world.string(s.worldspace);
            world.u32(static_cast<std::uint32_t>(s.exposure));
            world.vec(s.position);
            world.vec(s.normal);
            world.vec(s.tangent);
            world.f32(s.width);
            world.u32(s.style);
            world.f64(s.hour);
            world.f64(s.wash);
            world.u32(std::uint32_t(s.mark));
            world.f32(s.height);
            world.f32(s.opacity);
            world.u32(s.seed);
            world.u32(s.porous);
            world.f32(std::clamp(mRealTime - s.started, 0.f, PoolGrowthSeconds));
            // Only unchecked remote marks need the extra field in their bounded frame.
            if (s.pendingRain > 0.)
                world.f64(s.pendingRain);
            BloodRecords::append(encoded, BloodRecords::Splat, world.data);
        }
        for (const auto& [id, soles] : mShoes)
        {
            Writer world;
            world.u32(id.mIndex);
            world.u32(std::uint32_t(id.mContentFile));
            for (const auto& sole : soles)
            {
                world.f32(sole.blood);
                world.f32(std::clamp(sole.driesAt - mRealTime, 0.f, SoleDrySeconds));
                world.f64(sole.stainedHour);
            }
            BloodRecords::append(encoded, BloodRecords::Shoes, world.data);
        }
        for (const auto& [key, source] : mPoolSources)
        {
            const auto [id, outlet] = key;
            Writer world;
            world.u32(id.mIndex);
            world.u32(std::uint32_t(id.mContentFile));
            world.string(source.bone);
            world.vec(source.offset);
            world.f32(source.width);
            const float lifetime = outlet == BloodPoolOutlet::Impact ? PoolSourceSeconds : CutPoolSourceSeconds;
            world.f32(std::clamp(source.expires - mRealTime, 0.f, lifetime));
            world.u32(std::uint32_t(outlet));
            BloodRecords::append(encoded, BloodRecords::Pool, world.data);
        }
        struct Candidate
        {
            ESM::RefNum item;
            std::size_t index;
            const WeaponMark* mark;
        };
        std::vector<Candidate> candidates;
        for (const auto& [item, blood] : mItems)
            for (std::size_t i = 0; i < blood.marks.size(); ++i)
                candidates.push_back({ item, i, &blood.marks[i] });
        std::stable_sort(candidates.begin(), candidates.end(),
            [](const Candidate& a, const Candidate& b) { return a.mark->hour > b.mark->hour; });

        std::map<ESM::RefNum, std::bitset<MaxWeaponMarks>> selected;
        const std::size_t usedBytes = encoded.size();
        std::size_t remaining = usedBytes < MaxSaveBytes ? MaxSaveBytes - usedBytes : 0;
        for (const Candidate& c : candidates)
        {
            const auto& m = *c.mark;
            if (m.model.size() > MaxBloodString)
                continue;
            // Fixed fields in an item header and a mark, plus the two variable length fields.
            const bool newItem = selected.find(c.item) == selected.end();
            const std::size_t bytes = BloodRecords::HeaderBytes + 20 + 32 + m.model.size() + AnchorBytes * m.anchors->size();
            if (bytes > remaining || (newItem && selected.size() >= MaxSavedItems))
                continue;
            selected[c.item].set(c.index);
            remaining -= bytes;
        }
        for (const auto& [key, mask] : selected)
        {
            const auto& blood = mItems.at(key);
            for (std::size_t i = 0; i < blood.marks.size(); ++i)
            {
                if (!mask[i])
                    continue;
                const auto& m = blood.marks[i];
                Writer out;
                out.u32(key.mIndex);
                out.u32(std::uint32_t(key.mContentFile));
                out.f64(std::isfinite(m.wash) && m.wash > 0. ? m.wash : 0.);
                out.u32(1);
                out.u32(m.style);
                out.string(m.model);
                out.u32(m.ordinal);
                out.u32(std::uint32_t(m.fingerprint));
                out.u32(std::uint32_t(m.fingerprint >> 32));
                out.f64(m.hour);
                out.u32(m.anchors->size());
                for (const auto& a : *m.anchors)
                {
                    for (auto index : a.indices)
                        out.u32(index);
                    for (unsigned k = 0; k < 3; ++k)
                        out.f32(a.weights[k]);
                    out.f32(a.uv.x());
                    out.f32(a.uv.y());
                }
                BloodRecords::append(encoded, BloodRecords::Weapon, out.data);
            }
        }
        return encoded;
    }

    bool BrutalBlood::load(std::string_view data, const std::map<int, int>* contentFiles)
    {
        if (data.empty())
        {
            clear();
            return true;
        }
        auto readRef = [&](Reader& in) {
            ESM::RefNum id{ in.u32(), std::int32_t(in.u32()) };
            if (contentFiles && id.hasContentFile())
            {
                const auto it = contentFiles->find(id.mContentFile);
                if (it == contentFiles->end())
                    return ESM::RefNum{};
                id.mContentFile = it->second;
            }
            return id;
        };

        std::size_t remainingGeometry = MaxSaveBytes;
        std::map<ESM::RefNum, ItemBlood> items;
        std::deque<Splat> splats;
        std::array<std::size_t, 4> markCounts{};
        decltype(mShoes) shoes;
        decltype(mPoolSources) sources;
        std::uint32_t nextId = mNextId;

        auto decodeSplat = [&](Reader& in, bool legacy, bool framed) {
            Splat s;
            s.worldspace = in.string();
            s.exposure = RainExposure(in.u32());
            s.position = in.vec();
            s.normal = in.vec();
            s.tangent = in.vec();
            s.width = in.f32();
            s.height = s.width;
            s.style = in.u32();
            s.hour = in.f64();
            s.wash = in.f64();
            if (!legacy)
            {
                const auto mark = in.u32();

                s.height = in.f32();
                s.opacity = in.f32();
                s.seed = in.u32();
                s.porous = in.u32() != 0;
                s.started = mRealTime - std::clamp(in.f32(), 0.f, PoolGrowthSeconds);
                if (mark > std::uint32_t(Mark::Footprint))
                {
                    ESM::SaveRecovery::discard("Unknown blood mark type");
                    return;
                }
                s.mark = Mark(mark);
                if (framed && in.data.size() - in.p == sizeof(double))
                    s.pendingRain = in.f64();
            }
            const auto group = budgetGroup(s.mark);
            if (markCounts[unsigned(group)] >= markLimit(group) || !validSplat(s))
            {
                ESM::SaveRecovery::discard("Invalid blood splat");
                return;
            }
            ++markCounts[unsigned(group)];
            s.id = nextId++;
            splats.push_back(std::move(s));
        };

        auto decodeShoes = [&](Reader& in, bool requireExactSize) {
            const auto id = readRef(in);
            std::array<Sole, 2> soles{};
            for (auto& sole : soles)
            {
                sole.blood = std::clamp(in.f32(), 0.f, 1.f);
                sole.driesAt = mRealTime + std::clamp(in.f32(), 0.f, SoleDrySeconds);
                sole.stainedHour = in.f64();
            }
            if (requireExactSize && in.p != in.data.size())
            {
                ESM::SaveRecovery::discard("Invalid blood sole record");
                return;
            }
            if (id.isSet() && (shoes.size() < MaxShoeOwners || shoes.contains(id)))
                shoes.emplace(id, soles);
        };

        auto decodePool = [&](Reader& in, bool hasCutOutlets, bool requireExactSize) {
            const auto id = readRef(in);
            PoolSource source;
            source.bone = in.string();
            source.offset = in.vec();
            source.width = in.f32();
            const float remaining = in.f32();
            const auto outlet = hasCutOutlets ? in.u32() : std::uint32_t(BloodPoolOutlet::Impact);
            if ((requireExactSize && in.p != in.data.size()) || !(source.width > 0.f && source.width <= 200.f)
                || outlet > std::uint32_t(BloodPoolOutlet::RightArmFragment))
            {
                ESM::SaveRecovery::discard("Invalid pool source");
                return;
            }
            const float lifetime
                = outlet == std::uint32_t(BloodPoolOutlet::Impact) ? PoolSourceSeconds : CutPoolSourceSeconds;
            source.expires = mRealTime + std::clamp(remaining, 0.f, lifetime);
            const auto key = std::make_pair(id, BloodPoolOutlet(outlet));
            if (id.isSet() && (sources.size() < MaxPools || sources.contains(key)))
                sources.emplace(key, std::move(source));
        };

        if (data.starts_with("BWB4"))
        {
            if (data.size() > MaxSaveBytes)
                return false;
            forEachWorldBloodFrame(data, [&](BloodRecords::Type type, std::string_view payload) {
                try
                {
                    Reader in{ payload, 0 };
                    switch (type)
                    {
                        case BloodRecords::Weapon:
                        {
                            const auto key = readRef(in);
                            const double wash = in.f64();
                            const auto marks = in.u32();
                            if (wash < 0. || marks > MaxWeaponMarks)
                            {
                                ESM::SaveRecovery::discard("Invalid weapon blood mark");
                                return;
                            }
                            std::vector<WeaponMark> parsedMarks;
                            std::size_t pendingBytes = 0;
                            bool truncated = false;
                            for (unsigned j = 0; j < marks; ++j)
                            {
                                WeaponMark m;
                                m.wash = wash;
                                m.style = in.u32();
                                m.model = in.string();
                                m.ordinal = in.u32();
                                m.fingerprint = in.u32();
                                m.fingerprint |= std::uint64_t(in.u32()) << 32;
                                m.hour = in.f64();
                                const auto size = in.u32();
                                if (size > (payload.size() - in.p) / AnchorBytes)
                                {
                                    ESM::SaveRecovery::discard("Invalid weapon blood mark");
                                    truncated = true;
                                    break;
                                }
                                const std::size_t bytes = std::size_t(size) * AnchorBytes;
                                if (m.style >= Style_Count || m.ordinal > 4096 || !size || size % 3
                                    || size > MaxWeaponMarkVertices)
                                {
                                    in.p += bytes;
                                    ESM::SaveRecovery::discard("Invalid weapon blood mark");
                                    continue;
                                }
                                const std::size_t anchorsStart = in.p;
                                auto anchors = std::make_shared<WeaponAnchors>();
                                anchors->reserve(size);
                                bool validAnchors = true;
                                for (unsigned k = 0; k < size; ++k)
                                {
                                    SceneUtil::SurfaceDecals::Anchor a;
                                    for (auto& index : a.indices)
                                    {
                                        index = in.u32();
                                        if (index > 65535)
                                            validAnchors = false;
                                    }
                                    float u = 0.f, v = 0.f;
                                    if (validAnchors)
                                    {
                                        for (unsigned w = 0; w < 3; ++w)
                                            if (!in.tryF32(a.weights[w]))
                                                validAnchors = false;
                                        if (validAnchors && (!in.tryF32(u) || !in.tryF32(v)))
                                            validAnchors = false;
                                    }
                                    if (!validAnchors)
                                    {
                                        in.p = anchorsStart + bytes;
                                        break;
                                    }
                                    a.uv = { u, v };
                                    anchors->push_back(a);
                                }
                                if (!validAnchors
                                    || !SceneUtil::SurfaceDecals::validateAnchors(*anchors, MaxWeaponMarkVertices))
                                {
                                    ESM::SaveRecovery::discard("Invalid weapon blood mark");
                                    continue;
                                }
                                if (key.isSet() && pendingBytes + bytes <= remainingGeometry
                                    && (items.size() < MaxSavedItems || items.contains(key)))
                                {
                                    pendingBytes += bytes;
                                    m.anchors = std::move(anchors);
                                    parsedMarks.push_back(std::move(m));
                                }
                            }
                            if (!truncated && in.p != payload.size())
                            {
                                ESM::SaveRecovery::discard("Invalid weapon blood mark");
                                return;
                            }
                            if (!parsedMarks.empty())
                            {
                                remainingGeometry -= pendingBytes;
                                auto& target = items[key];
                                for (auto& mark : parsedMarks)
                                    if (target.marks.size() < MaxWeaponMarks)
                                        target.marks.push_back(std::move(mark));
                            }
                            break;
                        }
                        case BloodRecords::Splat:
                        {
                            const auto before = splats.size();
                            decodeSplat(in, false, true);
                            if (splats.size() > before && in.p != payload.size())
                            {
                                --markCounts[unsigned(budgetGroup(splats.back().mark))];
                                splats.pop_back();
                                ESM::SaveRecovery::discard("Invalid blood splat");
                            }
                            break;
                        }
                        case BloodRecords::Shoes:
                            decodeShoes(in, true);
                            break;
                        case BloodRecords::Pool:
                            decodePool(in, true, true);
                            break;
                        default:
                            ESM::SaveRecovery::discard("Damaged blood mark");
                            break;
                    }
                }
                catch (const std::exception&)
                {
                    ESM::SaveRecovery::discard("Damaged blood mark");
                }
            });

            clear();
            mItems = std::move(items);
            for (auto& [key, blood] : mItems)
                blood.revision = nextRevision();
            mSplats = std::move(splats);
            mHasUncheckedSplats = std::any_of(mSplats.begin(), mSplats.end(),
                [](const Splat& s) { return s.exposure == RainExposure::Unchecked; });
            mShoes = std::move(shoes);
            mPoolSources = std::move(sources);
            mNextId = nextId;
            mNextScan = 0;
            return true;
        }

        const auto version = data.substr(0, 4);
        const bool legacy = version == "BWB1";
        const bool hasCutOutlets = version == "BWB3";
        if (!legacy && version != "BWB2" && !hasCutOutlets)
            return false;
        try
        {
            Reader in{ data };
            // Older writers could exceed the size budget. Consume their complete record while
            // bounding the retained geometry, so that the following world sections still load.
            const auto itemCount = in.u32();
            if (itemCount > (data.size() - in.p) / 20)
                return false;
            for (unsigned i = 0; i < itemCount; ++i)
            {
                const auto key = readRef(in);
                ItemBlood blood;
                double wash = in.f64();
                if (wash < 0.)
                {
                    ESM::SaveRecovery::discard("Invalid weapon blood wash");
                    wash = 0.;
                }
                const auto marks = in.u32();
                if (marks > MaxWeaponMarks)
                    return false;
                for (unsigned j = 0; j < marks; ++j)
                {
                    WeaponMark m;
                    m.wash = wash;
                    m.style = in.u32();
                    m.model = in.string();
                    m.ordinal = in.u32();
                    m.fingerprint = in.u32();
                    m.fingerprint |= std::uint64_t(in.u32()) << 32;
                    m.hour = in.f64();
                    const auto size = in.u32();
                    if (size > (data.size() - in.p) / AnchorBytes)
                        return false;
                    const std::size_t bytes = std::size_t(size) * AnchorBytes;
                    if (m.style >= Style_Count || m.ordinal > 4096 || !size || size % 3 || size > MaxWeaponMarkVertices)
                    {
                        in.p += bytes;
                        ESM::SaveRecovery::discard("Invalid weapon blood mark");
                        continue;
                    }
                    if (!key.isSet() || bytes > remainingGeometry || (items.size() >= MaxSavedItems && !items.contains(key)))
                    {
                        in.p += bytes;
                        continue;
                    }
                    const std::size_t anchorsStart = in.p;
                    auto anchors = std::make_shared<WeaponAnchors>();
                    anchors->reserve(size);
                    bool validAnchors = true;
                    for (unsigned k = 0; k < size; ++k)
                    {
                        SceneUtil::SurfaceDecals::Anchor a;
                        for (auto& index : a.indices)
                        {
                            index = in.u32();
                            if (index > 65535)
                                validAnchors = false;
                        }
                        float u = 0.f, v = 0.f;
                        if (validAnchors)
                        {
                            for (unsigned w = 0; w < 3; ++w)
                                if (!in.tryF32(a.weights[w]))
                                    validAnchors = false;
                            if (validAnchors && (!in.tryF32(u) || !in.tryF32(v)))
                                validAnchors = false;
                        }
                        if (!validAnchors)
                        {
                            in.p = anchorsStart + bytes;
                            break;
                        }
                        a.uv = { u, v };
                        anchors->push_back(a);
                    }
                    if (!validAnchors || !SceneUtil::SurfaceDecals::validateAnchors(*anchors, MaxWeaponMarkVertices))
                    {
                        ESM::SaveRecovery::discard("Invalid weapon blood mark");
                        continue;
                    }
                    remainingGeometry -= bytes;
                    m.anchors = std::move(anchors);
                    blood.marks.push_back(std::move(m));
                }
                if (!blood.marks.empty())
                {
                    auto& target = items[key];
                    for (auto& mark : blood.marks)
                        if (target.marks.size() < MaxWeaponMarks)
                            target.marks.push_back(std::move(mark));
                }
            }
            const auto splatCount = in.u32();
            if (splatCount > MaxSplats + MaxPools + MaxPrints)
                return false;
            for (unsigned i = 0; i < splatCount; ++i)
                decodeSplat(in, legacy, false);
            if (!legacy)
            {
                const auto shoeCount = in.u32();
                if (shoeCount > MaxShoeOwners)
                    return false;
                for (unsigned i = 0; i < shoeCount; ++i)
                    decodeShoes(in, false);
                const auto sourceCount = in.u32();
                if (sourceCount > MaxPools)
                    return false;
                for (unsigned i = 0; i < sourceCount; ++i)
                    decodePool(in, hasCutOutlets, false);
            }
            if (in.p != data.size())
                return false;
            clear();
            mItems = std::move(items);
            for (auto& [key, blood] : mItems)
                blood.revision = nextRevision();
            mSplats = std::move(splats);
            mHasUncheckedSplats = std::any_of(mSplats.begin(), mSplats.end(),
                [](const Splat& s) { return s.exposure == RainExposure::Unchecked; });
            mShoes = std::move(shoes);
            mPoolSources = std::move(sources);
            mNextId = nextId;
            mNextScan = 0;
            return true;
        }
        catch (const std::exception& error)
        {
            Log(Debug::Warning) << "Brutal blood data rejected: " << error.what();
            return false;
        }
    }

    std::map<std::string, double> BrutalBlood::stats() const
    {
        std::size_t items = 0, marks = 0;
        for (const auto& [key, blood] : mItems)
            if (!blood.marks.empty())
            {
                ++items;
                marks += blood.marks.size();
            }
        std::map<std::string, double> result{ { "weaponItems", double(items) }, { "weaponMarks", double(marks) },
            { "weaponAdds", double(mWeaponAdds) }, { "splats", double(mSplats.size()) },
            { "splatsBuilt", double(mBuilt.size()) }, { "splatsThrown", double(mThrown) },
            { "splatsLanded", double(mLanded) }, { "splatBuilds", double(mBuiltCount) },
            { "splatSlowestMs", mSlowestBuildMs },
            { "rainSplatChecks", double(mRainSplatChecks) }, { "rainPeakSplatChecks", double(mRainPeakSplatChecks) },
            { "rainActorChecks", double(mRainActorChecks) },
            { "splatBatches", mSplatBatches ? double(mSplatBatches->getNumChildren()) : 0. },
            { "splatBatchBuilds", double(mSplatBatchBuilds) },
            { "growingPools", double(std::ranges::count_if(mBuilt, [](const auto& entry) { return entry.second.growth.valid(); })) },
            { "proceduralMasks", double(mProceduralLooks.size()) },
            { "worldAvailable", sInstance ? 1. : 0. },
            { "weaponAvailable", const_cast<BrutalBlood*>(this)->hasStyle(Style_Slash) ? 1. : 0. },
            { "prewarmed", mPrewarmCompleted ? 1. : 0. } };
        result["pools"] = result["sprayGroups"] = result["footprints"] = 0.;
        result["wallGroups"] = result["leftFootprints"] = result["rightFootprints"] = 0.;
        result["poolsBuilt"] = result["wallGroupsBuilt"] = result["footprintsBuilt"] = 0.;
        result["largestSprayWidth"] = result["largestSprayStretch"] = 0.;
        result["stainedActors"] = double(mShoes.size());
        result["pendingPools"] = double(mPoolSources.size());
        result["pendingCutPools"] = double(std::ranges::count_if(mPoolSources, [](const auto& entry) {
            return entry.first.second != BloodPoolOutlet::Impact;
        }));
        const double hour = now();
        for (const auto& splat : mSplats)
        {
            if (splat.mark == Mark::Pool)
            {
                ++result["pools"];
                result["poolsBuilt"] += mBuilt.contains(splat.id);
                result["poolX"] = splat.position.x();
                result["poolY"] = splat.position.y();
                result["poolZ"] = splat.position.z();
                result["poolWidth"] = splat.width;
                result["poolHeight"] = splat.height;
                result["poolTangentX"] = splat.tangent.x();
                result["poolTangentY"] = splat.tangent.y();
                result["poolPorous"] = splat.porous ? 1. : 0.;
                result["poolGrowth"] = poolScale(splat, hour);
            }
            else if (splat.mark == Mark::Footprint)
            {
                ++result["footprints"];
                result["footprintsBuilt"] += mBuilt.contains(splat.id);
                ++result[(splat.seed & 1u) ? "leftFootprints" : "rightFootprints"];
                result["latestFootprintOpacity"] = splat.opacity;
            }
            else if (splat.mark == Mark::Spray)
            {
                ++result["sprayGroups"];
                result["largestSprayWidth"] = std::max(result["largestSprayWidth"], double(splat.width));
                result["largestSprayStretch"] = std::max(result["largestSprayStretch"], double(splat.width / splat.height));
                if (std::abs(splat.normal.z()) < .45f)
                {
                    ++result["wallGroups"];
                    result["wallGroupsBuilt"] += mBuilt.contains(splat.id);
                }
            }
        }
        return result;
    }
}
