#include <components/misc/brutalconstants.hpp>
#include "effectmanager.hpp"
#include "brutalparticlebatch.hpp"
#include "renderprewarm.hpp"

#include <osg/PositionAttitudeTransform>
#include <osg/Billboard>
#include <osg/Geometry>
#include <osg/BlendFunc>
#include <osg/Depth>
#include <components/fallback/fallback.hpp>
#include <components/sceneutil/depth.hpp>
#include <components/sceneutil/material.hpp>
#include <components/resource/imagemanager.hpp>
#include <components/sceneutil/texturetype.hpp>
#include <components/settings/values.hpp>
#include <components/vfs/manager.hpp>
#include <components/debug/debuglog.hpp>
#include <cmath>
#include <chrono>
#include <osgUtil/IncrementalCompileOperation>


#include <components/resource/resourcesystem.hpp>
#include <components/resource/scenemanager.hpp>

#include <components/sceneutil/controller.hpp>

#include "animation.hpp"
#include "util.hpp"
#include "vismask.hpp"

#include <algorithm>
#include <tuple>

namespace MWRender
{
    namespace
    {
        float procRand(uint32_t& state)
        {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            return float(state & 0x00ffffffu) / float(0x01000000u);
        }

        float smoothStep(float x)
        {
            x = std::clamp(x, 0.f, 1.f);
            return x * x * (3.f - 2.f * x);
        }

        osg::ref_ptr<osg::Image> allocRgba(int w, int h)
        {
            osg::ref_ptr<osg::Image> img = new osg::Image;
            img->allocateImage(w, h, 1, GL_RGBA, GL_UNSIGNED_BYTE);
            std::fill_n(img->data(), static_cast<std::size_t>(w) * h * 4, static_cast<unsigned char>(0));
            return img;
        }

        void writeBloodPixel(unsigned char* px, float cov, float shade, bool coloredRed, float alphaScale = 1.f)
        {
            const unsigned char a = static_cast<unsigned char>(std::clamp(cov * alphaScale, 0.f, 1.f) * 255.f);
            if (a <= px[3])
                return;
            if (coloredRed)
            {
                const float r = std::clamp(0.42f - 0.24f * shade, 0.12f, 0.50f);
                const float g = std::clamp(0.05f - 0.035f * shade, 0.01f, 0.07f);
                const float b = std::clamp(0.04f - 0.025f * shade, 0.01f, 0.06f);
                px[0] = static_cast<unsigned char>(r * 255.f);
                px[1] = static_cast<unsigned char>(g * 255.f);
                px[2] = static_cast<unsigned char>(b * 255.f);
            }
            else
            {
                const float v = std::clamp(0.86f - 0.34f * shade, 0.40f, 0.96f);
                const unsigned char g = static_cast<unsigned char>(v * 255.f);
                px[0] = g;
                px[1] = g;
                px[2] = g;
            }
            px[3] = a;
        }

        osg::ref_ptr<osg::Image> makeProceduralDropImage(bool coloredRed)
        {
            constexpr int w = 128, h = 64;
            auto img = allocRgba(w, h);
            struct Drop { float cx, cy, rx, ry, ang; };
            std::vector<Drop> drops;
            uint32_t rng = 0x51a3f219u;
            // Leading elongated droplets on +X with trailing fine spray behind on -X.
            drops.push_back({ 0.42f, 0.04f, 0.22f, 0.15f, 0.15f });
            drops.push_back({ 0.22f, -0.06f, 0.18f, 0.11f, -0.10f });
            drops.push_back({ 0.62f, -0.02f, 0.11f, 0.08f, 0.08f });
            for (int i = 0; i < 18; ++i)
            {
                const float x = -0.82f + 1.56f * procRand(rng);
                const float spread = 0.22f + 0.36f * (1.f - (x + 0.85f) * 0.4f);
                const float y = (procRand(rng) * 2.f - 1.f) * spread;
                const float rx = 0.04f + 0.085f * procRand(rng);
                const float ry = rx * (0.45f + 0.45f * procRand(rng));
                drops.push_back({ x, y, rx, ry, (procRand(rng) * 2.f - 1.f) * 0.5f });
            }
            for (int y = 1; y + 1 < h; ++y)
            {
                const float ny = (float(y) + 0.5f) * 2.f / float(h) - 1.f;
                for (int x = 1; x + 1 < w; ++x)
                {
                    const float nx = (float(x) + 0.5f) * 2.f / float(w) - 1.f;
                    float cov = 0.f;
                    for (const auto& d : drops)
                    {
                        const float dx = nx - d.cx;
                        const float dy = ny - d.cy;
                        const float c = std::cos(d.ang), s = std::sin(d.ang);
                        const float lx = (dx * c + dy * s) / d.rx;
                        const float ly = (-dx * s + dy * c) / d.ry;
                        const float dist = std::hypot(lx, ly);
                        const float ripple = 0.10f * std::sin(nx * 19.f + ny * 23.f);
                        cov = std::max(cov, smoothStep((1.f + ripple - dist) * 4.5f));
                    }
                    if (cov > 0.02f)
                        writeBloodPixel(img->data(x, y), cov, cov * 0.7f, coloredRed);
                }
            }
            return img;
        }

        osg::ref_ptr<osg::Image> makeProceduralSplashImage(bool coloredRed, uint32_t seed)
        {
            constexpr int s = 128;
            auto img = allocRgba(s, s);
            struct Blob { float cx, cy, rx, ry, ang; };
            std::vector<Blob> blobs;
            uint32_t rng = seed;
            // Offset jagged core + radiating detached satellite drops (never a puffy circle).
            for (int i = 0; i < 6; ++i)
            {
                const float a = procRand(rng) * 6.2831853f;
                const float r = 0.06f + 0.18f * procRand(rng);
                blobs.push_back({ std::cos(a) * r + 0.08f, std::sin(a) * r,
                    0.10f + 0.12f * procRand(rng), 0.06f + 0.09f * procRand(rng), a });
            }
            for (int i = 0; i < 24; ++i)
            {
                const float a = procRand(rng) * 6.2831853f;
                const float r = 0.22f + 0.62f * procRand(rng);
                const float rx = 0.03f + 0.065f * procRand(rng);
                const float ry = rx * (0.40f + 0.55f * procRand(rng));
                blobs.push_back({ std::cos(a) * r, std::sin(a) * r, rx, ry, a });
            }
            for (int y = 1; y + 1 < s; ++y)
            {
                const float ny = (float(y) + 0.5f) * 2.f / float(s) - 1.f;
                for (int x = 1; x + 1 < s; ++x)
                {
                    const float nx = (float(x) + 0.5f) * 2.f / float(s) - 1.f;
                    float cov = 0.f;
                    for (const auto& b : blobs)
                    {
                        const float dx = nx - b.cx;
                        const float dy = ny - b.cy;
                        const float cs = std::cos(b.ang), sn = std::sin(b.ang);
                        const float lx = (dx * cs + dy * sn) / b.rx;
                        const float ly = (-dx * sn + dy * cs) / b.ry;
                        const float dist = std::hypot(lx, ly);
                        const float ripple = 0.12f * std::sin(nx * 27.f - ny * 21.f);
                        cov = std::max(cov, smoothStep((1.f + ripple - dist) * 5.0f));
                    }
                    if (cov > 0.02f)
                        writeBloodPixel(img->data(x, y), cov, cov * 0.75f, coloredRed);
                }
            }
            return img;
        }

        osg::ref_ptr<osg::Image> makeProceduralCoreImage(bool coloredRed)
        {
            constexpr int s = 128;
            auto img = allocRgba(s, s);
            struct Dot { float cx, cy, r; };
            std::vector<Dot> dots;
            uint32_t rng = 0x7c12b84du;
            for (int i = 0; i < 32; ++i)
            {
                const float a = procRand(rng) * 6.2831853f;
                const float rad = 0.10f + 0.78f * std::sqrt(procRand(rng));
                dots.push_back({ std::cos(a) * rad, std::sin(a) * rad, 0.025f + 0.055f * procRand(rng) });
            }
            for (int y = 1; y + 1 < s; ++y)
            {
                const float ny = (float(y) + 0.5f) * 2.f / float(s) - 1.f;
                for (int x = 1; x + 1 < s; ++x)
                {
                    const float nx = (float(x) + 0.5f) * 2.f / float(s) - 1.f;
                    float cov = 0.f;
                    for (const auto& d : dots)
                        cov = std::max(cov, smoothStep((d.r - std::hypot(nx - d.cx, ny - d.cy)) * 35.f));
                    if (cov > 0.02f)
                        writeBloodPixel(img->data(x, y), cov, cov * 0.65f, coloredRed, 0.9f);
                }
            }
            return img;
        }

        osg::ref_ptr<osg::Image> makeProceduralSingleDropImage(bool coloredRed)
        {
            // Single crisp velocity-aligned blood droplet (teardrop + tapered tail),
            // oriented along +X so alignVelocity stretches each independent droplet naturally.
            constexpr int w = 64, h = 32;
            auto img = allocRgba(w, h);
            for (int y = 1; y + 1 < h; ++y)
            {
                const float ny = (float(y) + 0.5f) * 2.f / float(h) - 1.f;
                for (int x = 1; x + 1 < w; ++x)
                {
                    const float nx = (float(x) + 0.5f) * 2.f / float(w) - 1.f;
                    // Asymmetric teardrop: bulbous leading edge around x = +0.42, fine tapered tail toward x = -0.85.
                    const float t = std::clamp((nx + 0.88f) / 1.72f, 0.f, 1.f);
                    const float profile = std::pow(t, 0.65f) * std::sqrt(std::max(0.f, 1.f - t * t * 0.92f));
                    const float halfWidth = 0.72f * profile;
                    float cov = 0.f;
                    if (halfWidth > 0.01f && nx > -0.88f && nx < 0.86f)
                    {
                        const float d = std::abs(ny) / halfWidth;
                        cov = smoothStep((1.f - d) * 3.8f);
                    }
                    // Tiny satellite micro-bead behind the tail for liquid breakup.
                    const float sat = std::hypot((nx + 0.76f) / 0.12f, (ny - 0.10f) / 0.16f);
                    cov = std::max(cov, smoothStep((1.f - sat) * 3.5f) * 0.85f);
                    if (cov > 0.02f)
                    {
                        const float hl = std::clamp(1.f - std::hypot((nx - 0.36f) / 0.45f, (ny + 0.12f) / 0.5f), 0.f, 1.f);
                        writeBloodPixel(img->data(x, y), cov, hl, coloredRed, 0.96f);
                    }
                }
            }
            return img;
        }

        osg::ref_ptr<osg::Image> makeProceduralBoneSplinterImage(int shape)
        {
            // Single angular fractured bone fragment (never a repeated multi-shard cluster stamp).
            constexpr int s = 64;
            auto img = allocRgba(s, s);
            for (int y = 1; y + 1 < s; ++y)
            {
                const float ny = (float(y) + 0.5f) * 2.f / float(s) - 1.f;
                for (int x = 1; x + 1 < s; ++x)
                {
                    const float nx = (float(x) + 0.5f) * 2.f / float(s) - 1.f;
                    float d = 2.f;
                    float ridge = 0.f;
                    if (shape == 0)
                    {
                        // Long jagged bone splinter with slight curvature and chipped tip.
                        const float curve = ny - 0.10f * nx * nx + 0.05f * std::sin(nx * 5.f);
                        const float taper = 0.24f * (1.f - 0.55f * std::abs(nx - 0.15f));
                        const float u = nx / 0.84f;
                        const float v = curve / std::max(0.05f, taper);
                        d = 0.55f * (std::abs(u) + std::abs(v)) + 0.45f * std::max(std::abs(u), std::abs(v));
                        ridge = std::clamp(0.5f - curve * 2.2f, 0.f, 1.f);
                    }
                    else
                    {
                        // Short asymmetric broken bone chip / wedge.
                        const float u = (nx + 0.18f * ny) / 0.62f;
                        const float v = (ny - 0.28f * nx) / 0.44f;
                        const float notch = (nx > 0.1f && ny > 0.05f) ? 0.22f : 0.f;
                        d = 0.72f * (std::abs(u) + std::abs(v)) + 0.28f * std::max(std::abs(u), std::abs(v)) + notch;
                        ridge = std::clamp(0.55f - (nx + ny) * 0.45f, 0.f, 1.f);
                    }
                    const float a = smoothStep((1.f - d) * 6.5f);
                    if (a > 0.02f)
                    {
                        const float shade = 0.72f + 0.28f * ridge * std::clamp(1.f - d * 0.6f, 0.f, 1.f);
                        auto* px = img->data(x, y);
                        const unsigned char g = static_cast<unsigned char>(std::clamp(shade, 0.f, 1.f) * 255.f);
                        px[0] = g;
                        px[1] = g;
                        px[2] = g;
                        px[3] = static_cast<unsigned char>(a * 255.f);
                    }
                }
            }
            return img;
        }

        osg::ref_ptr<osg::Image> makeProceduralBoneDustImage()
        {
            constexpr int s = 64;
            auto img = allocRgba(s, s);
            for (int y = 1; y + 1 < s; ++y)
            {
                const float ny = (float(y) + 0.5f) * 2.f / float(s) - 1.f;
                for (int x = 1; x + 1 < s; ++x)
                {
                    const float nx = (float(x) + 0.5f) * 2.f / float(s) - 1.f;
                    const float r = std::hypot(nx, ny);
                    // Subtle irregular dry-dust wisp (low alpha, breaks up smoothly).
                    const float wobble = 0.16f * std::sin(nx * 5.f + ny * 3.f) * std::cos(ny * 6.f - nx * 4.f);
                    float a = std::max(0.f, 1.f - (r + wobble) * 1.15f);
                    a = a * a * 0.34f;
                    if (a > 0.01f)
                    {
                        auto* px = img->data(x, y);
                        const unsigned char g = static_cast<unsigned char>(std::clamp(0.84f + 0.12f * a, 0.f, 1.f) * 255.f);
                        px[0] = g;
                        px[1] = g;
                        px[2] = g;
                        px[3] = static_cast<unsigned char>(std::clamp(a, 0.f, 0.38f) * 255.f);
                    }
                }
            }
            return img;
        }

        osg::ref_ptr<osg::Image> makeProceduralSparkImage()
        {
            constexpr int w = 32, h = 64;
            auto img = allocRgba(w, h);
            for (int y = 0; y < h; ++y)
            {
                const float ny = (float(y) + 0.5f) * 2.f / float(h) - 1.f;
                for (int x = 0; x < w; ++x)
                {
                    const float nx = (float(x) + 0.5f) * 2.f / float(w) - 1.f;
                    const float core = std::exp(-(nx * nx * 16.f + ny * ny * 3.6f));
                    const float glow = std::exp(-(nx * nx * 4.5f + ny * ny * 1.8f));
                    const float v = std::clamp(0.75f * core + 0.35f * glow, 0.f, 1.f);
                    auto* px = img->data(x, y);
                    px[0] = static_cast<unsigned char>(std::clamp(v * 1.2f, 0.f, 1.f) * 255.f);
                    px[1] = static_cast<unsigned char>(std::clamp(v * 0.85f + 0.25f * core, 0.f, 1.f) * 255.f);
                    px[2] = static_cast<unsigned char>(std::clamp(v * 0.30f + 0.70f * core, 0.f, 1.f) * 255.f);
                    px[3] = static_cast<unsigned char>(std::clamp(v * 1.35f, 0.f, 1.f) * 255.f);
                }
            }
            return img;
        }
    }

    EffectManager::EffectManager(osg::ref_ptr<osg::Group> parent, Resource::ResourceSystem* resourceSystem)
        : mParentNode(std::move(parent))
        , mResourceSystem(resourceSystem)
    {
        if (mResourceSystem)
        {
            if (const auto* vfs = mResourceSystem->getVFS())
            {
                mDmBloodAvailable = vfs->exists(VFS::Path::NormalizedView("textures/brutal_dm/blood_drop.png"));
                mDmSparksAvailable = vfs->exists(VFS::Path::NormalizedView("textures/brutal_dm/spark.png"));
            }
        }
    }

    EffectManager::~EffectManager()
    {
        clear();
    }

    osg::Vec3f EffectManager::sampleCustomBloodColor(int bloodType)
    {
        if (const auto it = mCustomBloodColors.find(bloodType); it != mCustomBloodColors.end())
            return it->second;
        osg::Vec3f result(0.48f, 0.64f, 0.24f);
        const std::string key = "Blood_Texture_" + std::to_string(bloodType);
        const std::string_view texName = Fallback::Map::getString(key);
        if (!texName.empty())
        {
            const auto* vfs = mResourceSystem->getVFS();
            const VFS::Path::Normalized candidates[] = {
                VFS::Path::Normalized("textures/" + std::string(texName)),
                VFS::Path::Normalized(texName),
            };
            for (const auto& candidate : candidates)
            {
                if (!vfs->exists(candidate))
                    continue;
                try
                {
                    osg::ref_ptr<osg::Image> img = mResourceSystem->getImageManager()->getImage(candidate);
                    if (img && img->s() > 0 && img->t() > 0)
                    {
                        double sumR = 0.0, sumG = 0.0, sumB = 0.0, sumW = 0.0;
                        const int stepX = std::max(1, img->s() / 32);
                        const int stepY = std::max(1, img->t() / 32);
                        for (int y = 0; y < img->t(); y += stepY)
                            for (int x = 0; x < img->s(); x += stepX)
                            {
                                const osg::Vec4f c = img->getColor(x, y);
                                const float w = c.a();
                                if (w > 0.1f)
                                {
                                    sumR += c.r() * w;
                                    sumG += c.g() * w;
                                    sumB += c.b() * w;
                                    sumW += w;
                                }
                            }
                        if (sumW > 1e-3)
                        {
                            result.set(float(sumR / sumW), float(sumG / sumW), float(sumB / sumW));
                            const float peak = std::max({ result.x(), result.y(), result.z(), 0.01f });
                            if (peak < 0.55f)
                                result *= (0.55f / peak);
                        }
                    }
                }
                catch (const std::exception&)
                {
                }
                break;
            }
        }
        mCustomBloodColors[bloodType] = result;
        return result;
    }

    void EffectManager::prewarmBrutalImpacts()
    {
        if (mBrutalPrewarmAttempted || !Settings::game().mBrutalImpactEffects)
            return;
        mBrutalPrewarmAttempted = true;
        const auto started = std::chrono::steady_clock::now();
        // Template slots:
        //  0: legacy blood blotch    1: legacy steel spark      2: red directional drop
        //  3: red core droplets      4: 47-frame blood spray    5: red spatter
        //  6: red diagonal slash     7: red droplet burst       8: tintable grayscale drop
        //  9: tintable grayscale slash 10: tintable grayscale burst
        // 11: procedural bone shards 12: procedural dry bone dust 13: gold Dwemer additive spark
        // 14: short bone chip        15: fine red droplet       16: fine tintable droplet
        // 17: fiery orange comet spark 18: hot needle spark     19: forked twin spark
        // 20: metallic clash starburst flash                    21: molten orange ember
        constexpr const char* paths[kBrutalTemplateCount]{
            "textures/brutal_dm/blood.png",
            "textures/brutal_dm/spark.png",
            "textures/brutal_dm/blood_drop.png",
            "textures/brutal_dm/blood_core.png",
            "textures/brutal_dm/blood_spray_00.png",
            "textures/brutal_dm/blood_spatter.png",
            "textures/brutal_dm/blood_slash.png",
            "textures/brutal_dm/blood_burst.png",
            "textures/brutal_dm/blood_drop_tint.png",
            "textures/brutal_dm/blood_slash_tint.png",
            "textures/brutal_dm/blood_burst_tint.png",
            nullptr, // 11: single long bone splinter
            nullptr, // 12: subtle dry bone dust
            "textures/brutal_dm/spark.png", // 13: Dwemer brass spark
            nullptr, // 14: single short bone chip
            nullptr, // 15: single fine red droplet
            nullptr, // 16: single fine tintable droplet
            "textures/brutal_sparks/spark_streak.png",  // 17
            "textures/brutal_sparks/spark_needle.png",  // 18
            "textures/brutal_sparks/spark_cluster.png", // 19
            "textures/brutal_sparks/spark_flash.png",   // 20
            "textures/brutal_sparks/spark_ember.png",   // 21
        };
        for (int index = 0; index < kBrutalTemplateCount; ++index)
        {
            const bool legacySpark = (index == 1 || index == 13);
            const bool customSparkStreak = (index >= 17 && index <= 19);
            const bool customSparkSquare = (index == 20 || index == 21);
            const bool spark = legacySpark || customSparkStreak || customSparkSquare;
            const bool goldSpark = (index == 13);
            const bool wideDrop = (index == 2 || index == 8 || index == 15 || index == 16);
            try
            {
                osg::ref_ptr<osg::Image> loadedImage;
                bool loadedFromVfs = false;
                if (paths[index] != nullptr)
                {
                    const VFS::Path::NormalizedView path(paths[index]);
                    if (mResourceSystem->getVFS()->exists(path))
                    {
                        loadedImage = mResourceSystem->getImageManager()->getImage(path);
                        loadedFromVfs = (loadedImage != nullptr);
                    }
                }
                if (!loadedImage)
                {
                    // Procedural synthesis guarantees zero vanilla Morrowind cloud fallback
                    // even without Dark Messiah assets imported, and supplies bone/dust textures.
                    switch (index)
                    {
                        case 1:
                        case 13:
                        case 17:
                        case 18:
                        case 19:
                        case 20:
                        case 21:
                            loadedImage = makeProceduralSparkImage();
                            break;
                        case 2:
                            loadedImage = makeProceduralDropImage(true);
                            break;
                        case 3:
                            loadedImage = makeProceduralCoreImage(true);
                            break;
                        case 4:
                            loadedImage = makeProceduralSplashImage(true, 0x1943a7c1u);
                            break;
                        case 0:
                        case 5:
                            loadedImage = makeProceduralSplashImage(true, 0x2a91c411u);
                            break;
                        case 6:
                            loadedImage = makeProceduralSplashImage(true, 0x6f318b23u);
                            break;
                        case 7:
                            loadedImage = makeProceduralSplashImage(true, 0x91e52d47u);
                            break;
                        case 8:
                            loadedImage = makeProceduralDropImage(false);
                            break;
                        case 9:
                            loadedImage = makeProceduralSplashImage(false, 0x6f318b23u);
                            break;
                        case 10:
                            loadedImage = makeProceduralSplashImage(false, 0x91e52d47u);
                            break;
                        case 11:
                            loadedImage = makeProceduralBoneSplinterImage(0);
                            break;
                        case 12:
                            loadedImage = makeProceduralBoneDustImage();
                            break;
                        case 14:
                            loadedImage = makeProceduralBoneSplinterImage(1);
                            break;
                        case 15:
                            loadedImage = makeProceduralSingleDropImage(true);
                            break;
                        case 16:
                            loadedImage = makeProceduralSingleDropImage(false);
                            break;
                        default:
                            break;
                    }
                }
                if (!loadedImage)
                    continue;
                if (legacySpark && loadedFromVfs && loadedImage->getPixelFormat() == GL_RGBA
                    && loadedImage->getDataType() == GL_UNSIGNED_BYTE)
                {
                    // Dark Messiah's effects/spark.vtf has an opaque alpha channel (255) over a black
                    // background. Derive smooth luminance alpha so pure-black corners stay fully
                    // transparent without dimming the additive incandescent core.
                    osg::ref_ptr<osg::Image> alphaImage = new osg::Image(*loadedImage, osg::CopyOp::DEEP_COPY_ALL);
                    for (unsigned level = 0; level < alphaImage->getNumMipmapLevels(); ++level)
                    {
                        const int width = std::max(1, alphaImage->s() >> level);
                        const int height = std::max(1, alphaImage->t() >> level);
                        auto* data = alphaImage->getMipmapData(level);
                        const auto rowBytes = osg::Image::computeRowWidthInBytes(width, GL_RGBA,
                            GL_UNSIGNED_BYTE, alphaImage->getPacking());
                        for (int y = 0; y < height; ++y)
                            for (int x = 0; x < width; ++x)
                            {
                                unsigned char* px = data + y * rowBytes + x * 4;
                                const unsigned int peak = std::max({ px[0], px[1], px[2] });
                                px[3] = static_cast<unsigned char>(std::min(255u, peak * 4u));
                            }
                    }
                    loadedImage = std::move(alphaImage);
                }
                osg::ref_ptr<osg::Texture2D> texture = new osg::Texture2D(loadedImage);
                texture->setWrap(osg::Texture::WRAP_S, osg::Texture::CLAMP_TO_EDGE);
                texture->setWrap(osg::Texture::WRAP_T, osg::Texture::CLAMP_TO_EDGE);
                mResourceSystem->getSceneManager()->applyFilterSettings(texture);
                osg::ref_ptr<osg::Billboard> billboard = new osg::Billboard;
                billboard->setMode(osg::Billboard::POINT_ROT_EYE);
                billboard->setNormal(osg::Vec3f(0, -1, 0));
                const float height = customSparkSquare ? 1.f
                    : customSparkStreak ? 0.46f
                    : legacySpark ? 0.50f
                    : wideDrop ? 0.5f : 1.f;
                osg::ref_ptr<osg::Geometry> geometry = osg::createTexturedQuadGeometry(
                    osg::Vec3f(-0.5f, 0, -height * .5f), osg::Vec3f(1, 0, 0), osg::Vec3f(0, 0, height));
                if (legacySpark || (!loadedFromVfs && (customSparkStreak || customSparkSquare)))
                {
                    // Legacy spark.png / procedural fallback is vertical (32x64); rotate UVs 90 deg
                    // so the long streak aligns with BrutalParticleBatch's velocity axis (+X).
                    auto* uvs = static_cast<osg::Vec2Array*>(geometry->getTexCoordArray(0));
                    if (uvs && uvs->size() == 4)
                    {
                        (*uvs)[0].set(1.f, 0.f);
                        (*uvs)[1].set(0.f, 0.f);
                        (*uvs)[2].set(0.f, 1.f);
                        (*uvs)[3].set(1.f, 1.f);
                    }
                }
                geometry->setNodeMask(Mask_ParticleSystem);
                geometry->setUseDisplayList(false);
                geometry->setUseVertexBufferObjects(true);
                osg::ref_ptr<osg::Vec4Array> colors = new osg::Vec4Array;
                colors->push_back(spark ? osg::Vec4(0, 0, 0, 1) : osg::Vec4(1, 1, 1, 1));
                geometry->setColorArray(colors, osg::Array::BIND_OVERALL);
                billboard->addDrawable(geometry);
                auto* state = billboard->getOrCreateStateSet();
                state->setMode(GL_LIGHTING, osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE);
                mBrutalTemplateLit[index] = !spark;
                const bool redBloodTemplate = index == 0 || (index >= 2 && index <= 7) || index == 15;
                const bool boneTemplate = index == 11 || index == 12 || index == 14;
                const osg::Vec4f sparkEmission = goldSpark
                    ? osg::Vec4f(1.0f, 0.72f, 0.20f, 1.f)
                    : legacySpark
                        ? osg::Vec4f(1.0f, 0.64f, 0.18f, 1.f)
                        : osg::Vec4f(1.0f, 1.0f, 1.0f, 1.f);
                osg::ref_ptr<SceneUtil::Material> material = spark
                    ? new SceneUtil::Material({
                        .mDiffuse = { 0.f, 0.f, 0.f, 1.f },
                        .mAmbient = { 0.f, 0.f, 0.f, 1.f },
                        .mEmission = sparkEmission,
                        .mVertexColorMode = SceneUtil::VertexColorModes::Diffuse,
                    })
                    : new SceneUtil::Material({
                        .mDiffuse = { 1.f, 1.f, 1.f, 1.f },
                        .mAmbient = { 1.f, 1.f, 1.f, 1.f },
                        // Dark Messiah's colored blood textures bake deep crimson RGB; a modest
                        // emission floor keeps droplets legible in dim interiors while scene light
                        // still drives highlights outdoors. Grayscale tint templates stay at 0 so
                        // emission never washes out custom blood colors.
                        .mEmission = redBloodTemplate ? osg::Vec4f(0.32f, 0.32f, 0.32f, 1.f)
                            : boneTemplate ? osg::Vec4f(0.18f, 0.18f, 0.18f, 1.f)
                            : osg::Vec4f(0.f, 0.f, 0.f, 1.f),
                        .mVertexColorMode = SceneUtil::VertexColorModes::AmbientAndDiffuse,
                    });
                material->setStateSet(state, osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE);
                state->setMode(GL_CULL_FACE, osg::StateAttribute::OFF);
                state->setTextureAttributeAndModes(0, texture, osg::StateAttribute::ON);
                state->setTextureAttribute(0, new SceneUtil::TextureType("diffuseMap"));
                state->setAttributeAndModes(spark
                        ? new osg::BlendFunc(GL_SRC_ALPHA, GL_ONE, GL_ZERO, GL_ONE)
                        : new osg::BlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA));
                state->setAttributeAndModes(new SceneUtil::AutoDepth(osg::Depth::LEQUAL, 0, 1, false));
                state->setRenderingHint(osg::StateSet::TRANSPARENT_BIN);
                mResourceSystem->getSceneManager()->setUpNormalsRTForStateSet(state, false);
                mResourceSystem->getSceneManager()->recreateShaders(billboard);
                if (auto* compile = mResourceSystem->getSceneManager()->getIncrementalCompileOperation())
                {
                    compile->add(billboard);
                    mBrutalCompileQueued[index] = true;
                }
                // This node never enters the scene and consumes no particle RNG.
                mBrutalImpactTemplates[index] = std::move(billboard);
                if (index == 4 && loadedFromVfs)
                {
                    // Dark Messiah's 47-frame VTF animation, decoded by the importer.
                    // Immutable states are selected by age; no texture IO on a cut.
                    std::vector<osg::ref_ptr<osg::StateSet>> frames;
                    for (unsigned frame = 0; frame < 47; ++frame)
                    {
                        const std::string number = (frame < 10 ? "0" : "") + std::to_string(frame);
                        const VFS::Path::Normalized framePath("textures/brutal_dm/blood_spray_" + number + ".png");
                        if (!mResourceSystem->getVFS()->exists(framePath)) { frames.clear(); break; }
                        osg::ref_ptr<osg::Texture2D> image = new osg::Texture2D(mResourceSystem->getImageManager()->getImage(framePath));
                        image->setWrap(osg::Texture::WRAP_S, osg::Texture::CLAMP_TO_EDGE);
                        image->setWrap(osg::Texture::WRAP_T, osg::Texture::CLAMP_TO_EDGE);
                        mResourceSystem->getSceneManager()->applyFilterSettings(image);
                        osg::ref_ptr<osg::StateSet> frameState = new osg::StateSet(*mBrutalImpactTemplates[index]->getStateSet(), osg::CopyOp::SHALLOW_COPY);
                        frameState->setTextureAttributeAndModes(0, image, osg::StateAttribute::ON);
                        frames.push_back(frameState);
                    }
                    mCutSprayFrames = std::move(frames);
                }
            }
            catch (const std::exception& error)
            {
                Log(Debug::Warning) << "Could not prepare combat impact resources: " << error.what();
            }
        }
        mBrutalPrewarmMilliseconds = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - started).count();
    }

    void EffectManager::updateBrutalPrewarm(const osg::Vec3f& eye, const osg::Vec3f& forward, float nearClip)
    {
        prewarmBrutalImpacts();
        if (!mBrutalPrewarmAttempted)
            return;
        if (!mBrutalWarmDrawAttempted)
        {
            mBrutalWarmDrawAttempted = true;
            mBrutalWarmTransform = new osg::PositionAttitudeTransform;
            for (const auto& prepared : mBrutalImpactTemplates)
            {
                if (!prepared)
                    continue;
                osg::ref_ptr<osg::Billboard> billboard = new osg::Billboard;
                billboard->setMode(osg::Billboard::POINT_ROT_EYE);
                billboard->setNormal(osg::Vec3f(0, -1, 0));
                billboard->setStateSet(prepared->getStateSet());
                billboard->addDrawable(new osg::Geometry(
                    *static_cast<osg::Geometry*>(prepared->getDrawable(0)), osg::CopyOp::SHALLOW_COPY));
                mBrutalWarmTransform->addChild(billboard);
            }
            mBrutalWarmDraw = ClippedRenderPrewarm::attach(mBrutalWarmTransform, mParentNode);
        }
        if (mBrutalWarmDraw && mBrutalWarmTransform)
        {
            // Cull against a small bound in front of the real view; the draw
            // callback clips the actual vertices behind the eye without pixels.
            mBrutalWarmTransform->setPosition(eye + forward * std::max(nearClip * 2.f, 4.f));
            if (mBrutalWarmDraw->update())
                mBrutalWarmTransform = nullptr;
        }
    }

    void EffectManager::addEffect(VFS::Path::NormalizedView model, std::string_view textureOverride,
        const osg::Vec3f& worldPosition, float scale, bool isMagicVFX, bool useAmbientLight, std::string_view effectId,
        bool loop)
    {
        osg::ref_ptr<osg::Node> node = mResourceSystem->getSceneManager()->getInstance(model);

        node->setNodeMask(Mask_Effect);

        Effect effect;
        effect.mAnimTime = std::make_shared<EffectAnimationTime>();
        effect.mLoop = loop;
        effect.mEffectId = effectId;

        SceneUtil::FindMaxControllerLengthVisitor findMaxLengthVisitor;
        node->accept(findMaxLengthVisitor);
        effect.mMaxControllerLength = findMaxLengthVisitor.getMaxLength();

        osg::ref_ptr<osg::PositionAttitudeTransform> trans = new osg::PositionAttitudeTransform;
        trans->setPosition(worldPosition);
        trans->setScale(osg::Vec3f(scale, scale, scale));
        trans->addChild(node);

        effect.mTransform = trans;

        SceneUtil::AssignControllerSourcesVisitor assignVisitor(effect.mAnimTime);
        node->accept(assignVisitor);

        if (isMagicVFX)
            overrideFirstRootTexture(VFS::Path::toNormalized(textureOverride), mResourceSystem, *node);
        else
            overrideTexture(VFS::Path::toNormalized(textureOverride), mResourceSystem, *node);

        mParentNode->addChild(trans);

        if (useAmbientLight)
        {
            // Morrowind has a white ambient light attached to the root VFX node of the scenegraph
            SceneUtil::configureSunAmbientOverride(osg::Vec4f(1, 1, 1, 1), node->getOrCreateStateSet());
        }

        mResourceSystem->getSceneManager()->setUpNormalsRTForStateSet(node->getOrCreateStateSet(), false);

        mEffects.push_back(std::move(effect));
    }

    std::map<std::string, double> EffectManager::getBrutalImpactStats() const
    {
        const bool enabled = Settings::game().mBrutalImpactEffects;
        return { {"enabled", enabled ? 1.0 : 0.0},
            {"bloodAvailable", enabled ? 1.0 : 0.0},
            {"sparksAvailable", enabled ? 1.0 : 0.0},
            {"dmBloodAvailable", mDmBloodAvailable ? 1.0 : 0.0},
            {"dmSparksAvailable", mDmSparksAvailable ? 1.0 : 0.0},
            {"spawnedBlood", double(mBrutalBloodCount)}, {"spawnedSparks", double(mBrutalSparkCount)},
            {"cutSprayFrames",double(mCutSprayFrames.size())},
            {"decapBursts", double(mBrutalDecapitationBursts)},
            {"decapParticles", double(mBrutalDecapitationParticles)},
            {"decapLowerX", mBrutalDecapitationLower.x()},
            {"decapLowerY", mBrutalDecapitationLower.y()},
            {"decapLowerZ", mBrutalDecapitationLower.z()},
            {"decapUpperX", mBrutalDecapitationUpper.x()},
            {"decapUpperY", mBrutalDecapitationUpper.y()},
            {"decapUpperZ", mBrutalDecapitationUpper.z()},
            {"decapLowerNormalX", mBrutalDecapitationLowerNormal.x()},
            {"decapLowerNormalY", mBrutalDecapitationLowerNormal.y()},
            {"decapLowerNormalZ", mBrutalDecapitationLowerNormal.z()},
            {"decapUpperNormalX", mBrutalDecapitationUpperNormal.x()},
            {"decapUpperNormalY", mBrutalDecapitationUpperNormal.y()},
            {"decapUpperNormalZ", mBrutalDecapitationUpperNormal.z()},
            {"decapVelocityX", mBrutalDecapitationVelocity.x()},
            {"decapVelocityY", mBrutalDecapitationVelocity.y()},
            {"decapVelocityZ", mBrutalDecapitationVelocity.z()},
            {"batches", double(std::count_if(mBrutalParticleBatches.begin(), mBrutalParticleBatches.end(),
                [](const auto& entry) { return entry.second.attached; }))},
            {"cachedBatches", double(mBrutalParticleBatches.size())}, {"batchBuilds", double(mBrutalBatchBuilds)},
            {"alive", double(mBrutalParticles.size())}, {"limit", 1536.0},
            {"bloodPrepared", mBrutalImpactTemplates[2] ? 1.0 : 0.0},
            {"sparksPrepared", mBrutalImpactTemplates[1] ? 1.0 : 0.0},
            {"preparationMilliseconds", mBrutalPrewarmMilliseconds},
            {"bloodCompileQueued", mBrutalCompileQueued[2] ? 1.0 : 0.0},
            {"sparksCompileQueued", mBrutalCompileQueued[1] ? 1.0 : 0.0},
            {"warmDrawables", mBrutalWarmDraw ? double(mBrutalWarmDraw->drawableCount()) : 0.0},
            {"warmDrawn", mBrutalWarmDraw && mBrutalWarmDraw->drawn() ? 1.0 : 0.0},
            {"warmTimedOut", mBrutalWarmDraw && mBrutalWarmDraw->timedOut() ? 1.0 : 0.0} };
    }

    bool EffectManager::spawnBrutalImpact(std::string_view kind, const osg::Vec3f& position,
        const osg::Vec3f& direction, float intensity, bool power, int bloodType, std::string_view woundKind)
    {
        constexpr std::size_t maxParticles = 1536;
        const bool wallSpark = kind == "wall_sparks";
        const bool spark = kind == "sparks" || wallSpark;
        // The held blades of a clinch: the parry clash, repeated small and close to the steel.
        const bool clinchSpark = kind == "sparks" && woundKind == "weapon_clinch";
        const bool guardSpark
            = clinchSpark || (kind == "sparks" && (woundKind == "weapon_block" || woundKind == "shield_block"));
        const bool fountain = kind == "cutfountain";
        const bool bloodHit = kind == "blood";
        const int variant = spark ? 1
            : bloodHit ? 2
            : (kind == "cutdrop" || fountain) ? 2
            : kind == "cutcore" ? 3
            : kind == "cutspray" ? 4
            : kind == "cutspatter" ? 5
            : -1;
        const bool flow = !spark && !bloodHit && variant >= 2;
        if (!Settings::game().mBrutalEnabled
            || (spark ? !Settings::game().mBrutalSparkEffects : !Settings::game().mBrutalBloodEffects)
            || variant < 0 || (flow && intensity <= .0001f) || !Settings::game().mBrutalImpactEffects
            || mBrutalParticles.size() >= maxParticles)
            return false;
        prewarmBrutalImpacts();
        const auto random = [this]() {
            mBrutalRandom ^= mBrutalRandom << 13;
            mBrutalRandom ^= mBrutalRandom >> 17;
            mBrutalRandom ^= mBrutalRandom << 5;
            return float(mBrutalRandom & 0x00ffffff) / float(0x01000000);
        };
        osg::Vec3f normal = direction;
        if (normal.normalize() < 0.001f) normal.set(0, 0, 1);
        osg::Vec3f tangent = normal ^ osg::Vec3f(0, 0, 1);
        if (tangent.normalize() < 0.001f) tangent.set(1, 0, 0);
        const osg::Vec3f bitangent = tangent ^ normal;

        if (bloodHit)
        {
            const float scale = std::clamp(intensity, 0.25f, 2.5f);
            const bool heavy = power || scale >= 1.75f;
            const bool isSlash = woundKind == "slash";
            const bool isChop = woundKind == "chop";
            const bool isThrust = woundKind == "thrust" || woundKind == "stab" || woundKind == "projectile";
            const bool isKick = woundKind == "kick";

            if (bloodType == 1)
            {
                // Skeletons / undead bone: many independent small-to-medium jagged bone
                // splinters (two distinct single-fragment silhouettes, varied aspect/scale/tone)
                // plus subtle fast-dissolving dry bone dust.
                if (!mBrutalImpactTemplates[11])
                    return false;
                const int shardCount = std::clamp(int(std::lround((heavy ? 36.f : 24.f) * std::clamp(scale, 0.55f, 1.35f))), 16, 48);
                const int dustCount = mBrutalImpactTemplates[12] ? (heavy ? 7 : 5) : 0;
                for (int i = 0; i < shardCount && mBrutalParticles.size() < maxParticles; ++i)
                {
                    BrutalParticle p;
                    const bool chip = ((i & 1) == 1) && mBrutalImpactTemplates[14];
                    p.variant = chip ? 14 : 11;
                    p.position = position + tangent * ((random() * 2.f - 1.f) * 4.5f)
                        + bitangent * ((random() * 2.f - 1.f) * 4.5f);
                    osg::Vec3f dir = normal * (0.45f + 0.70f * random())
                        + tangent * ((random() * 2.f - 1.f) * 1.15f)
                        + bitangent * ((random() * 2.f - 1.f) * 0.90f + 0.25f);
                    if (dir.normalize() < 1e-4f) dir = normal;
                    const float speedU = random();
                    p.velocity = dir * ((55.f + 195.f * speedU) * (heavy ? 1.18f : 1.f));
                    p.gravity = 620.f + 260.f * random();
                    p.drag = 0.45f + 0.55f * random();
                    // Skewed distribution: lots of tiny bone chips + a few medium splinters, zero big stamps.
                    const float sizeU = random();
                    p.size = (1.15f + 3.25f * sizeU * sizeU) * (heavy ? 1.12f : 1.f);
                    p.endSize = p.size * 0.88f;
                    p.aspect = chip ? (0.65f + 0.85f * random()) : (0.85f + 1.35f * random());
                    p.roll = random() * 6.2831853f;
                    p.rollRate = (random() < 0.5f ? -1.f : 1.f) * (7.f + 18.f * random());
                    p.life = 0.22f + 0.36f * random();
                    p.opacity = 0.95f;
                    const float tone = 0.68f + 0.62f * random();
                    const float warmth = 0.92f + 0.08f * random();
                    p.color.set(1.22f * tone, 1.14f * tone * warmth, 0.95f * tone * warmth);
                    mBrutalParticles.push_back(std::move(p));
                    ++mBrutalBloodCount;
                }
                for (int i = 0; i < dustCount && mBrutalParticles.size() < maxParticles; ++i)
                {
                    BrutalParticle p;
                    p.variant = 12;
                    p.position = position + tangent * ((random() * 2.f - 1.f) * 5.f)
                        + bitangent * ((random() * 2.f - 1.f) * 5.f);
                    p.velocity = normal * (18.f + 36.f * random())
                        + tangent * ((random() * 2.f - 1.f) * 42.f)
                        + bitangent * ((random() * 2.f - 1.f) * 30.f + 12.f);
                    p.gravity = 90.f;
                    p.drag = 3.2f;
                    p.size = (3.8f + 3.8f * random()) * (heavy ? 1.15f : 1.f);
                    p.endSize = p.size * 1.55f;
                    p.roll = random() * 6.2831853f;
                    p.rollRate = (random() < 0.5f ? -1.f : 1.f) * (1.5f + 3.f * random());
                    p.life = 0.18f + 0.16f * random();
                    p.opacity = 0.48f;
                    const float tone = 0.85f + 0.25f * random();
                    p.color.set(1.08f * tone, 1.02f * tone, 0.88f * tone);
                    mBrutalParticles.push_back(std::move(p));
                    ++mBrutalBloodCount;
                }
                return true;
            }

            if (bloodType == 2)
            {
                // Dwemer constructs / metal: brass-gold incandescent sparks + fine bronze metal shavings.
                if (!mBrutalImpactTemplates[13])
                    return false;
                const int sparkCount = std::clamp(int(std::lround((heavy ? 20.f : 14.f) * std::clamp(scale, 0.5f, 1.5f))), 8, 30);
                const int chipCount = mBrutalImpactTemplates[11] ? (heavy ? 10 : 6) : 0;
                for (int i = 0; i < sparkCount && mBrutalParticles.size() < maxParticles; ++i)
                {
                    BrutalParticle p;
                    p.variant = 13;
                    p.alignVelocity = true;
                    p.position = position + tangent * ((random() * 2.f - 1.f) * 2.f)
                        + bitangent * ((random() * 2.f - 1.f) * 2.f);
                    const float speedMul = 0.55f + 0.95f * random();
                    p.velocity = (normal * (40.f + 70.f * random())
                        + tangent * ((random() * 2.f - 1.f) * 195.f)
                        + bitangent * (-35.f + 175.f * random())) * speedMul;
                    p.gravity = 460.f;
                    p.drag = 2.0f;
                    p.size = (1.0f + 1.25f * random()) * (heavy ? 1.18f : 1.f);
                    p.aspect = 1.5f + 1.3f * random();
                    p.life = 0.18f + 0.28f * random();
                    p.opacity = heavy ? 1.35f : 1.15f;
                    mBrutalParticles.push_back(std::move(p));
                    ++mBrutalBloodCount;
                }
                for (int i = 0; i < chipCount && mBrutalParticles.size() < maxParticles; ++i)
                {
                    BrutalParticle p;
                    p.variant = ((i & 1) == 1 && mBrutalImpactTemplates[14]) ? 14 : 11;
                    p.position = position + tangent * ((random() * 2.f - 1.f) * 2.5f)
                        + bitangent * ((random() * 2.f - 1.f) * 2.5f);
                    p.velocity = normal * (55.f + 115.f * random())
                        + tangent * ((random() * 2.f - 1.f) * 135.f)
                        + bitangent * ((random() * 2.f - 1.f) * 95.f + 35.f);
                    p.gravity = 720.f + 180.f * random();
                    p.drag = 0.5f;
                    const float sizeU = random();
                    p.size = 0.95f + 1.75f * sizeU * sizeU;
                    p.aspect = 0.7f + 1.1f * random();
                    p.roll = random() * 6.2831853f;
                    p.rollRate = (random() < 0.5f ? -1.f : 1.f) * (10.f + 16.f * random());
                    p.life = 0.20f + 0.24f * random();
                    p.opacity = 0.92f;
                    const float tone = 0.75f + 0.45f * random();
                    p.color.set(0.72f * tone, 0.52f * tone, 0.20f * tone);
                    mBrutalParticles.push_back(std::move(p));
                    ++mBrutalBloodCount;
                }
                return true;
            }

            // Red flesh blood (bloodType == 0) or custom modded blood (bloodType >= 3).
            const bool customColor = bloodType != 0;
            const int fineDropVar = customColor ? 16 : 15;
            const int dropVar = customColor ? 8 : 2;
            const int slashVar = customColor ? 9 : 6;
            const int burstVar = customColor ? 10 : 7;
            const int spatterVar = customColor ? 10 : 5;
            if (!mBrutalImpactTemplates[dropVar])
                return false;
            const osg::Vec3f tint = customColor
                ? (sampleCustomBloodColor(bloodType) * 1.42f)
                : osg::Vec3f(1.40f, 1.38f, 1.38f);

            const float spreadT = isSlash ? 0.92f : isChop ? 0.34f : isThrust ? 0.36f : 0.68f;
            const float spreadB = isSlash ? 0.32f : isChop ? 0.80f : isThrust ? 0.34f : 0.54f;
            const float upBias = isChop ? 0.34f : isKick ? 0.24f : 0.18f;
            const float speedBase = isKick ? 75.f : isThrust ? 120.f : 95.f;
            const float speedSpan = isKick ? 95.f : 180.f;

            // Layer 1: high-count fine independent velocity-aligned droplets (varied sizes,
            // arcs, stretch & shade — eliminates repetitive large cluster stamps).
            const int fineCount = mBrutalImpactTemplates[fineDropVar]
                ? std::clamp(int(std::lround((heavy ? 28.f : isKick ? 14.f : 20.f) * std::clamp(scale, 0.50f, 1.35f))), 12, 38)
                : 0;
            for (int i = 0; i < fineCount && mBrutalParticles.size() < maxParticles; ++i)
            {
                BrutalParticle p;
                p.variant = fineDropVar;
                p.alignVelocity = true;
                osg::Vec3f dir = normal * (0.55f + 0.60f * random())
                    + tangent * ((random() * 2.f - 1.f) * spreadT * 1.15f)
                    + bitangent * ((random() * 2.f - 1.f) * spreadB * 1.15f + upBias * random());
                if (dir.normalize() < 1e-4f) dir = normal;
                p.position = position + tangent * ((random() * 2.f - 1.f) * 3.8f)
                    + bitangent * ((random() * 2.f - 1.f) * 3.8f);
                const float speedU = random();
                p.velocity = dir * ((speedBase * 0.72f + speedSpan * speedU) * (heavy ? 1.16f : 1.f));
                p.gravity = 680.f + 240.f * random();
                p.drag = 0.75f + 0.65f * random();
                const float sizeU = random();
                p.size = (0.95f + 2.85f * sizeU * sizeU) * (heavy ? 1.12f : isKick ? 0.85f : 1.f);
                p.endSize = p.size * 0.86f;
                p.aspect = 0.95f + 1.85f * random();
                p.life = 0.20f + 0.32f * random();
                p.opacity = 0.86f + 0.12f * random();
                const float shade = 0.64f + 0.56f * random();
                p.color = tint * shade;
                mBrutalParticles.push_back(std::move(p));
                ++mBrutalBloodCount;
            }

            // Layer 2: medium directional Dark Messiah droplet streaks (compact & varied).
            const int dropCount = std::clamp(
                int(std::lround((heavy ? 10.f : isKick ? 4.f : 7.f) * std::clamp(scale, 0.50f, 1.35f))), 4, 14);
            for (int i = 0; i < dropCount && mBrutalParticles.size() < maxParticles; ++i)
            {
                BrutalParticle p;
                p.variant = dropVar;
                p.alignVelocity = true;
                osg::Vec3f dir = normal * (0.70f + 0.45f * random())
                    + tangent * ((random() * 2.f - 1.f) * spreadT)
                    + bitangent * ((random() * 2.f - 1.f) * spreadB + upBias * random());
                if (dir.normalize() < 1e-4f) dir = normal;
                p.position = position + tangent * ((random() * 2.f - 1.f) * 3.f)
                    + bitangent * ((random() * 2.f - 1.f) * 3.f);
                p.velocity = dir * ((speedBase + speedSpan * 0.75f * random()) * (heavy ? 1.15f : 1.f));
                p.gravity = 700.f + 140.f * random();
                p.drag = 0.95f + 0.40f * random();
                const float sizeU = random();
                p.size = (2.6f + 3.8f * sizeU * sizeU) * (heavy ? 1.15f : isKick ? 0.85f : 1.f);
                p.endSize = p.size * 1.12f;
                p.aspect = 0.95f + 0.85f * random();
                p.life = 0.22f + 0.24f * random();
                p.opacity = 0.90f;
                const float shade = 0.72f + 0.44f * random();
                p.color = tint * shade;
                mBrutalParticles.push_back(std::move(p));
                ++mBrutalBloodCount;
            }

            // Layer 3: compact, short-lived wound-entry DM splash accent (1 normal, 2 heavy —
            // never dominates the burst with big repeated clusters).
            const int splashCount = heavy ? 2 : 1;
            for (int i = 0; i < splashCount && mBrutalParticles.size() < maxParticles; ++i)
            {
                const int chosenVar = (i == 0)
                    ? ((isSlash || isChop) ? slashVar : burstVar)
                    : (customColor ? burstVar : spatterVar);
                if (!mBrutalImpactTemplates[chosenVar])
                    continue;
                BrutalParticle p;
                p.variant = chosenVar;
                osg::Vec3f dir = normal * (0.8f + 0.35f * random())
                    + tangent * ((random() * 2.f - 1.f) * (spreadT * 0.45f))
                    + bitangent * ((random() * 2.f - 1.f) * (spreadB * 0.45f));
                if (dir.normalize() < 1e-4f) dir = normal;
                p.position = position + dir * (1.5f + 2.f * random());
                p.velocity = dir * ((35.f + 45.f * random()) * (heavy ? 1.18f : 1.f));
                p.gravity = 520.f;
                p.drag = 1.9f;
                p.size = (4.2f + 2.8f * random()) * (heavy ? 1.18f : isKick ? 0.80f : 1.f);
                p.endSize = p.size * 1.25f;
                p.roll = random() * 6.2831853f;
                p.rollRate = (random() < 0.5f ? -1.f : 1.f) * (4.5f + 5.f * random());
                p.life = 0.12f + 0.08f * random();
                p.opacity = 0.84f;
                const float shade = 0.80f + 0.32f * random();
                p.color = tint * shade;
                mBrutalParticles.push_back(std::move(p));
                ++mBrutalBloodCount;
            }

            // Layer 4: compact 47-frame directional arterial spray jet on heavy/power/crit red-blood strikes.
            if (!customColor && heavy && mBrutalImpactTemplates[4] && !mCutSprayFrames.empty()
                && mBrutalParticles.size() < maxParticles)
            {
                osg::Vec3f jetDir = normal + tangent * ((random() * 2.f - 1.f) * 0.18f)
                    + bitangent * ((random() * 2.f - 1.f) * 0.16f + 0.10f);
                if (jetDir.normalize() < 1e-4f) jetDir = normal;
                BrutalParticle p;
                p.variant = 4;
                p.alignDirection = true;
                p.direction = jetDir;
                p.size = 11.f + 4.5f * random();
                p.endSize = p.size * 1.25f;
                p.position = position + jetDir * (p.size * 0.25f);
                p.velocity = jetDir * (38.f + 35.f * random());
                p.gravity = 280.f;
                p.drag = 1.2f;
                p.life = 0.30f + 0.12f * random();
                p.opacity = 0.88f;
                p.color = tint;
                mBrutalParticles.push_back(std::move(p));
                ++mBrutalBloodCount;
            }
            return true;
        }

        if (guardSpark)
        {
            const float clampedIntensity = std::clamp(intensity, 0.25f, 3.f);
            const float sparkBoost = std::clamp(clampedIntensity - 1.f, 0.f, 1.5f);
            // Push spawned particles slightly outward toward the attacker/camera along `normal`
            // so exact sweep contacts on curved shields or guarding blades are never Z-occluded
            // behind the shield mesh, while preserving the exact logged contact point upstream.
            const osg::Vec3f burstOrigin = position + normal * (clinchSpark ? 1.f : 6.f);
            const float burstSize = clinchSpark ? .55f : 1.f;
            const float burstSpeed = clinchSpark ? .6f : 1.f;

            // 1. Blazing metallic clash starburst flash right at the contact point.
            if (mBrutalImpactTemplates[20])
            {
                const int flashCount = clinchSpark ? 1 : power ? 3 : 2;
                for (int f = 0; f < flashCount && mBrutalParticles.size() < maxParticles; ++f)
                {
                    BrutalParticle flash;
                    flash.spark = true;
                    flash.variant = 20;
                    const float jitter = f == 0 ? 0.f : 1.8f;
                    flash.position = burstOrigin + normal * (f * 0.6f)
                        + tangent * ((random() * 2.f - 1.f) * jitter)
                        + bitangent * ((random() * 2.f - 1.f) * jitter);
                    flash.velocity = normal * (8.f + 14.f * random());
                    flash.gravity = 0.f;
                    flash.drag = 6.f;
                    const float baseSize = (9.5f + 2.5f * sparkBoost)
                        * (power ? 1.22f : 1.f) * (f == 0 ? 1.f : (0.72f + 0.25f * random()));
                    flash.size = baseSize * burstSize;
                    flash.endSize = flash.size * 1.45f;
                    flash.roll = random() * 6.2831853f;
                    flash.rollRate = (random() < 0.5f ? -1.f : 1.f) * (1.5f + 3.5f * random());
                    flash.life = 0.085f + 0.045f * random();
                    flash.opacity = 1.f;
                    mBrutalParticles.push_back(std::move(flash));
                    ++mBrutalSparkCount;
                }
            }

            // 2. High-speed fiery orange streaks (comet, sharp needle, forked twin sparks).
            const int streakCount = std::clamp(
                int(std::lround(22.f * clampedIntensity * (power ? 1.35f : 1.f))), clinchSpark ? 5 : 16, 64);
            for (int i = 0; i < streakCount && mBrutalParticles.size() < maxParticles; ++i)
            {
                const float pick = random();
                int v = 1;
                if (pick < 0.45f && mBrutalImpactTemplates[17])
                    v = 17;
                else if (pick < 0.80f && mBrutalImpactTemplates[18])
                    v = 18;
                else if (mBrutalImpactTemplates[19])
                    v = 19;
                else if (mBrutalImpactTemplates[17])
                    v = 17;
                if (!mBrutalImpactTemplates[v])
                    continue;
                BrutalParticle particle;
                particle.spark = true;
                particle.variant = v;
                particle.life = 0.24f + 0.34f * random();
                const float sizeMul = (power ? 1.20f : 1.f) * (1.f + 0.18f * sparkBoost) * burstSize;
                particle.size = (1.85f + random() * 1.85f) * sizeMul;
                particle.endSize = particle.size * 0.50f;
                particle.opacity = 1.0f + 0.35f * sparkBoost;
                particle.aspect = (v == 18 ? 2.5f : 2.0f) + random() * 1.75f;
                particle.alignVelocity = true;
                particle.gravity = 460.f + 140.f * random();
                particle.drag = 1.9f + 0.7f * random();
                particle.position = burstOrigin + tangent * ((random() * 2.f - 1.f) * 2.2f)
                    + bitangent * ((random() * 2.f - 1.f) * 2.2f);
                const float speedMul = (0.52f + 1.08f * random()) * burstSpeed;
                particle.velocity = (normal * (42.f + 78.f * random())
                    + tangent * ((random() * 2.f - 1.f) * 215.f)
                    + bitangent * (-55.f + 195.f * random())) * speedMul;
                mBrutalParticles.push_back(std::move(particle));
                ++mBrutalSparkCount;
            }

            // 3. Glowing molten orange cinders/embers arcing outward under gravity.
            if (mBrutalImpactTemplates[21])
            {
                const int emberCount = clinchSpark ? 2 : power ? 14 : 10;
                for (int e = 0; e < emberCount && mBrutalParticles.size() < maxParticles; ++e)
                {
                    BrutalParticle ember;
                    ember.spark = true;
                    ember.variant = 21;
                    ember.position = burstOrigin + tangent * ((random() * 2.f - 1.f) * 2.6f)
                        + bitangent * ((random() * 2.f - 1.f) * 2.6f);
                    const float speedMul = (0.40f + 0.85f * random()) * burstSpeed;
                    ember.velocity = (normal * (32.f + 62.f * random())
                        + tangent * ((random() * 2.f - 1.f) * 150.f)
                        + bitangent * (25.f + 135.f * random())) * speedMul;
                    ember.gravity = 540.f + 180.f * random();
                    ember.drag = 1.15f + 0.5f * random();
                    ember.size = (1.7f + 1.9f * random()) * (power ? 1.18f : 1.f) * burstSize;
                    ember.endSize = ember.size * 0.32f;
                    ember.life = 0.36f + 0.42f * random();
                    ember.opacity = 0.95f;
                    mBrutalParticles.push_back(std::move(ember));
                    ++mBrutalSparkCount;
                }
            }
            return true;
        }

        const auto& prepared = mBrutalImpactTemplates[variant];
        if (!prepared) return false;
        const float flowIntensity = std::clamp(intensity, 0.f, 1.35f);
        const float sparkBoost = spark && !wallSpark ? std::clamp(intensity - 1.f, 0.f, 1.f) : 0.f;
        const int count = fountain
            ? std::clamp(int(std::lround(10.f * flowIntensity)), 1, 14)
            : flow ? 1
            : std::clamp(int(12.f * std::clamp(intensity, 0.1f, 3.f) * (power ? 1.5f : 1.f)), 1, 48);
        for (int i = 0; i < count && mBrutalParticles.size() < maxParticles; ++i)
        {
            BrutalParticle particle;
            particle.spark = spark;
            particle.position = position;
            particle.variant = variant;
            const osg::Vec3f spread(random() * 2.f - 1.f, random() * 2.f - 1.f, random() * 2.f - 0.4f);
            if (fountain)
            {
                // Dark Messiah CutBlood_Start arterial spray: dense core stream plus wider
                // arcing droplets stretched along velocity and gravitating downward.
                const float strength = std::clamp(flowIntensity, 0.15f, 1.25f);
                const float speedScale = 0.35f + 0.65f * strength;
                const bool wide = i >= (count * 3) / 5;
                const float cone = wide ? 0.56f : 0.22f;
                osg::Vec3f jetDir = normal + tangent * ((random() * 2.f - 1.f) * cone)
                    + bitangent * ((random() * 2.f - 1.f) * cone);
                if (normal.z() < 0.4f)
                    jetDir.z() = std::max(jetDir.z(), 0.14f) + (0.24f + 0.24f * random()) * strength;
                if (jetDir.normalize() < 1e-4f)
                    jetDir = normal;
                const float speed = (wide ? 115.f + 185.f * random() : 165.f + 165.f * random()) * speedScale;
                particle.position = position + tangent * ((random() * 2.f - 1.f) * 2.5f)
                    + bitangent * ((random() * 2.f - 1.f) * 2.5f);
                particle.velocity = jetDir * speed;
                particle.gravity = 760.f;
                particle.drag = 0.75f;
                particle.size = (6.f + 5.5f * random()) * (0.55f + 0.45f * strength);
                particle.endSize = particle.size * 1.25f;
                particle.aspect = 1.15f + 0.45f * random();
                particle.life = 0.45f + 0.45f * random();
                particle.opacity = std::clamp(0.45f + 0.55f * strength, 0.f, 0.95f);
                particle.alignVelocity = true;
            }
            else if (flow)
            {
                const float strength = std::clamp(flowIntensity, 0.05f, 1.25f);
                particle.opacity = std::clamp(strength, 0.f, 1.f);
                if (variant == 2)
                {
                    // Single gravity-driven blade drip.
                    particle.size = (4.f + random() * 3.f) * .6f;
                    particle.life = .5f + random() * .5f;
                    particle.velocity = normal * (12.f + random() * 24.f) + spread * 8.f;
                    particle.gravity = 360.f;
                    particle.aspect = 1.15f;
                    particle.alignVelocity = true;
                }
                else if (variant == 3)
                {
                    // Dark Messiah late-phase pulsing arterial blood_core droplets.
                    particle.size = (5.5f + random() * 6.f) * (0.5f + 0.5f * strength);
                    particle.endSize = particle.size * 1.2f;
                    particle.life = 0.55f + random() * 0.45f;
                    osg::Vec3f dir = normal + spread * 0.35f;
                    if (normal.z() < 0.35f)
                        dir.z() = std::max(dir.z(), 0.14f) + 0.22f * strength;
                    if (dir.normalize() < 1e-4f)
                        dir = normal;
                    particle.velocity = dir * ((55.f + 75.f * random()) * (0.45f + 0.55f * strength));
                    particle.gravity = 640.f;
                    particle.drag = 2.0f;
                    particle.roll = random() * 6.2831853f;
                    particle.rollRate = (random() * 2.f - 1.f) * 4.f;
                    particle.opacity = std::clamp(0.4f + 0.6f * strength, 0.f, 0.95f);
                }
                else if (variant == 4)
                {
                    // Dark Messiah 47-frame directional blood_spray jet anchored at the stump.
                    osg::Vec3f jetDir = normal + tangent * ((random() * 2.f - 1.f) * 0.18f)
                        + bitangent * ((random() * 2.f - 1.f) * 0.18f);
                    if (normal.z() < 0.35f)
                        jetDir.z() = std::max(jetDir.z(), 0.12f) + 0.18f * strength;
                    if (jetDir.normalize() < 1e-4f)
                        jetDir = normal;
                    particle.size = (18.f + random() * 14.f) * (0.45f + 0.55f * strength);
                    particle.endSize = particle.size * 1.35f;
                    particle.life = 0.65f + random() * 0.25f;
                    particle.position = position + jetDir * (particle.size * 0.3f);
                    particle.direction = jetDir;
                    particle.velocity = jetDir * ((25.f + random() * 35.f) * (0.4f + 0.6f * strength));
                    particle.gravity = 220.f;
                    particle.drag = 1.2f;
                    particle.opacity = std::clamp(0.45f + 0.55f * strength, 0.f, 0.95f);
                    particle.alignDirection = true;
                }
                else
                {
                    // Compact rotating arterial splash right at the severed stump mouth.
                    particle.size = (7.f + random() * 7.f) * (0.45f + 0.55f * strength);
                    particle.endSize = particle.size * 1.3f;
                    particle.life = 0.28f + random() * 0.24f;
                    particle.velocity = normal * ((25.f + random() * 55.f) * (0.4f + 0.6f * strength)) + spread * 25.f;
                    particle.gravity = 420.f;
                    particle.drag = 1.4f;
                    particle.roll = random() * 6.2831853f;
                    particle.rollRate = (random() < 0.5f ? -1.f : 1.f) * (3.f + 4.f * random());
                    particle.opacity = std::clamp(0.35f + 0.6f * strength, 0.f, 0.95f);
                }
            }
            else if (spark)
            {
                particle.life = 0.20f + 0.28f * random();
                particle.size = (1.1f + random() * 1.1f) * (power ? 1.15f : 1.f) * (1.f + 0.32f * sparkBoost);
                particle.opacity = 1.f + 0.9f * sparkBoost;
                particle.aspect = 1.6f + random() * 1.2f;
                particle.alignVelocity = true;
                particle.gravity = 420.f;
                particle.drag = 2.2f;
                particle.position = position + tangent * ((random() * 2.f - 1.f) * 1.8f)
                    + bitangent * ((random() * 2.f - 1.f) * 1.8f);
                // Scatter naturally across a 3D cone with varied speeds so fast streaks lead and embers trail.
                const float speedMul = 0.55f + 0.95f * random();
                particle.velocity = (normal * (wallSpark ? 14.f + 22.f * random() : 35.f + 65.f * random())
                    + tangent * ((random() * 2.f - 1.f) * 185.f)
                    + bitangent * (wallSpark ? 90.f + 150.f * random() : -45.f + 165.f * random())) * speedMul;
            }
            else
            {
                // Blood drops must read at first-person melee distance: larger and longer-lived.
                particle.life = 0.5f + 0.6f * random();
                particle.size = (8.f + random() * 10.f) * (power ? 1.25f : 1.f);
                particle.gravity = 180.f;
                particle.velocity = normal * (30.f + 75.f * random()) + spread * 45.f;
            }
            mBrutalParticles.push_back(std::move(particle));
            if (spark) ++mBrutalSparkCount; else ++mBrutalBloodCount;
        }
        return true;
    }

    bool EffectManager::spawnBrutalDecapitation(const osg::Vec3f& lowerCenter, const osg::Vec3f& lowerNormal,
        const osg::Vec3f& upperCenter, const osg::Vec3f& upperNormal, const osg::Vec3f& inheritedVelocity,
        float intensityScale)
    {
        constexpr std::size_t maxParticles = 1536;
        if (!Settings::game().mBrutalEnabled || !Settings::game().mBrutalBloodEffects
            || !Settings::game().mBrutalImpactEffects)
            return false;
        prewarmBrutalImpacts();
        if (!mBrutalImpactTemplates[2])
            return false;
        const float scale = std::clamp(intensityScale, 0.1f, 1.f);
        const float speedScale = 0.35f + 0.65f * scale;
        const float sizeScale = 0.55f + 0.45f * scale;
        const float opacityScale = 0.55f + 0.45f * scale;
        const int plumeCount = std::max(1, int(std::lround(28.f * scale)));
        const int arcStart = std::max(1, int(std::lround(16.f * scale)));
        const int tightEnd = std::max(1, int(std::lround(10.f * scale)));
        const int trailCount = std::max(1, int(std::lround(14.f * scale)));
        const int jetCount = scale < 0.6f ? 1 : 2;
        const int spatterCount = std::max(1, int(std::lround(3.f * scale)));
        if (mBrutalParticles.size() + 48 > maxParticles)
            return false;
        const auto random = [this]() {
            mBrutalRandom ^= mBrutalRandom << 13;
            mBrutalRandom ^= mBrutalRandom >> 17;
            mBrutalRandom ^= mBrutalRandom << 5;
            return float(mBrutalRandom & 0x00ffffff) / float(0x01000000);
        };
        const auto makeBasis = [](osg::Vec3f n) {
            if (n.normalize() < 0.001f) n.set(0.f, 0.f, 1.f);
            osg::Vec3f t = n ^ osg::Vec3f(0.f, 0.f, 1.f);
            if (t.normalize() < 0.001f) t.set(1.f, 0.f, 0.f);
            return std::tuple{ n, t, t ^ n };
        };
        const auto [lowN, lowT, lowB] = makeBasis(lowerNormal);
        const auto [upN, upT, upB] = makeBasis(upperNormal);
        osg::Vec3f swingDir = inheritedVelocity;
        if (swingDir.normalize() < 0.001f)
            swingDir = lowN;
        const auto [swN, swT, swB] = makeBasis(swingDir);
        const std::size_t first = mBrutalParticles.size();

        // Initial stump fountain plume + sweeping airborne blood spray arc (Dark Messiah
        // server decapitation burst + initial CutBlood_Start), replacing the old blood.png cloud.
        for (int i = 0; i < plumeCount && mBrutalParticles.size() < maxParticles; ++i)
        {
            BrutalParticle p;
            p.variant = 2;
            p.alignVelocity = true;
            p.gravity = 760.f;
            p.opacity = 0.95f * opacityScale;
            const bool arcFan = i >= arcStart;
            if (arcFan)
            {
                osg::Vec3f dir = swN * (0.65f + 0.35f * random())
                    + swT * ((random() * 2.f - 1.f) * 0.65f)
                    + swB * ((random() * 2.f - 1.f) * 0.45f)
                    + osg::Vec3f(0.f, 0.f, 0.30f + 0.45f * random());
                if (dir.normalize() < 1e-4f) dir = lowN;
                p.position = lowerCenter + swT * ((random() * 2.f - 1.f) * 5.f)
                    + osg::Vec3f(0.f, 0.f, (random() * 2.f - 1.f) * 3.f);
                p.velocity = dir * ((190.f + 240.f * random()) * speedScale);
                p.drag = 0.65f;
                p.size = (7.5f + 6.f * random()) * sizeScale;
                p.endSize = p.size * 1.25f;
                p.aspect = 1.25f + 0.45f * random();
                p.life = (0.60f + 0.55f * random()) * (0.65f + 0.35f * scale);
            }
            else
            {
                const float cone = i < tightEnd ? 0.24f : 0.58f;
                osg::Vec3f dir = lowN + lowT * ((random() * 2.f - 1.f) * cone)
                    + lowB * ((random() * 2.f - 1.f) * cone);
                if (lowN.z() < 0.5f)
                    dir.z() += 0.25f + 0.30f * random();
                if (dir.normalize() < 1e-4f) dir = lowN;
                p.position = lowerCenter + lowT * ((random() * 2.f - 1.f) * 3.f)
                    + lowB * ((random() * 2.f - 1.f) * 3.f);
                p.velocity = dir * ((175.f + 215.f * random()) * speedScale);
                p.drag = 0.70f;
                p.size = (7.f + 5.5f * random()) * sizeScale;
                p.endSize = p.size * 1.25f;
                p.aspect = 1.2f + 0.45f * random();
                p.life = (0.55f + 0.50f * random()) * (0.65f + 0.35f * scale);
            }
            mBrutalParticles.push_back(std::move(p));
            ++mBrutalBloodCount;
        }
        // Detached head / upper torso / limb fragment leaves a brief falling blood trail in flight.
        for (int i = 0; i < trailCount && mBrutalParticles.size() < maxParticles; ++i)
        {
            BrutalParticle p;
            p.variant = 2;
            p.alignVelocity = true;
            p.gravity = 760.f;
            p.drag = 0.70f;
            p.opacity = 0.90f * opacityScale;
            osg::Vec3f dir = upN + upT * ((random() * 2.f - 1.f) * 0.55f)
                + upB * ((random() * 2.f - 1.f) * 0.55f);
            if (dir.normalize() < 1e-4f) dir = upN;
            p.position = upperCenter + upT * ((random() * 2.f - 1.f) * 3.f)
                + upB * ((random() * 2.f - 1.f) * 3.f);
            p.velocity = inheritedVelocity * (0.45f + 0.35f * random()) + dir * ((95.f + 135.f * random()) * speedScale);
            p.velocity.z() += Misc::BrutalHeadSeparationSpeed * 0.6f * speedScale;
            p.size = (6.f + 5.f * random()) * sizeScale;
            p.endSize = p.size * 1.2f;
            p.aspect = 1.15f + 0.4f * random();
            p.life = (0.50f + 0.45f * random()) * (0.65f + 0.35f * scale);
            mBrutalParticles.push_back(std::move(p));
            ++mBrutalBloodCount;
        }
        if (mBrutalImpactTemplates[4])
        {
            for (int j = 0; j < jetCount && mBrutalParticles.size() < maxParticles; ++j)
            {
                osg::Vec3f jetDir = j == 0 ? lowN : (lowN * 0.7f + swN * 0.5f + osg::Vec3f(0.f, 0.f, 0.35f));
                if (jetDir.normalize() < 1e-4f) jetDir = lowN;
                BrutalParticle p;
                p.variant = 4;
                p.alignDirection = true;
                p.direction = jetDir;
                p.size = (24.f + 10.f * random()) * sizeScale;
                p.endSize = p.size * 1.35f;
                p.position = lowerCenter + jetDir * (p.size * 0.3f);
                p.velocity = jetDir * ((40.f + 45.f * random()) * speedScale);
                p.gravity = 220.f;
                p.drag = 1.1f;
                p.life = (0.70f + 0.25f * random()) * (0.65f + 0.35f * scale);
                p.opacity = 0.92f * opacityScale;
                mBrutalParticles.push_back(std::move(p));
                ++mBrutalBloodCount;
            }
            if (scale >= 0.6f && mBrutalParticles.size() < maxParticles)
            {
                BrutalParticle p;
                p.variant = 4;
                p.alignDirection = true;
                p.direction = upN;
                p.size = (18.f + 8.f * random()) * sizeScale;
                p.endSize = p.size * 1.3f;
                p.position = upperCenter + upN * (p.size * 0.25f);
                p.velocity = inheritedVelocity * 0.4f + upN * ((30.f + 30.f * random()) * speedScale);
                p.velocity.z() += Misc::BrutalHeadSeparationSpeed * 0.5f * speedScale;
                p.gravity = 240.f;
                p.drag = 1.2f;
                p.life = (0.55f + 0.2f * random()) * (0.65f + 0.35f * scale);
                p.opacity = 0.85f * opacityScale;
                mBrutalParticles.push_back(std::move(p));
                ++mBrutalBloodCount;
            }
        }
        if (mBrutalImpactTemplates[5])
        {
            for (int j = 0; j < spatterCount && mBrutalParticles.size() < maxParticles; ++j)
            {
                const bool onUpper = j == 2;
                const osg::Vec3f& center = onUpper ? upperCenter : lowerCenter;
                const osg::Vec3f& n = onUpper ? upN : lowN;
                BrutalParticle p;
                p.variant = 5;
                p.position = center;
                p.velocity = n * ((35.f + 55.f * random()) * speedScale)
                    + osg::Vec3f(random() * 2.f - 1.f, random() * 2.f - 1.f, random() * 2.f - 0.3f) * (30.f * speedScale);
                if (onUpper)
                    p.velocity += inheritedVelocity * 0.4f;
                p.gravity = 420.f;
                p.drag = 1.4f;
                p.size = (10.f + 7.f * random()) * sizeScale;
                p.endSize = p.size * 1.3f;
                p.roll = random() * 6.2831853f;
                p.rollRate = (random() < 0.5f ? -1.f : 1.f) * (3.f + 4.f * random());
                p.life = (0.30f + 0.22f * random()) * (0.65f + 0.35f * scale);
                p.opacity = 0.90f * opacityScale;
                mBrutalParticles.push_back(std::move(p));
                ++mBrutalBloodCount;
            }
        }
        ++mBrutalDecapitationBursts;
        mBrutalDecapitationParticles += mBrutalParticles.size() - first;
        mBrutalDecapitationLower = lowerCenter;
        mBrutalDecapitationUpper = upperCenter;
        mBrutalDecapitationLowerNormal = lowerNormal;
        mBrutalDecapitationUpperNormal = upperNormal;
        mBrutalDecapitationVelocity = inheritedVelocity;
        return true;
    }

    void EffectManager::removeEffect(std::string_view effectId)
    {
        mEffects.erase(std::remove_if(mEffects.begin(), mEffects.end(),
                           [effectId, this](Effect& effect) {
                               if (effectId == effect.mEffectId)
                               {
                                   mParentNode->removeChild(effect.mTransform);
                                   return true;
                               }

                               return false;
                           }),
            mEffects.end());
    }

    void EffectManager::queueCutBlood(std::string_view kind,const osg::Vec3f& position,
        const osg::Vec3f& direction,float intensity)
    {
        // A bone callback runs inside scene UPDATE. Defer graph insertion to
        // the normal effect update rather than invalidate an ancestor's child iterator.
        if (mPendingCutBlood.size() < 1024)
            mPendingCutBlood.push_back({std::string(kind), position, direction, intensity});
    }

    void EffectManager::updateBrutalParticleBatches(float dt)
    {
        if (mBrutalParticles.empty() && mBrutalParticleBatches.empty())
            return;

        using Key = std::pair<int, int>;
        thread_local std::map<Key, std::vector<BrutalParticleBatch::Particle>> particles;
        for (auto& [_, list] : particles)
            list.clear();

        const bool blendFrames = dt > 0.f && dt < 0.015f;
        for (const auto& particle : mBrutalParticles)
        {
            const float progress = particle.life > 0.f ? std::clamp(particle.age / particle.life, 0.f, 1.f) : 1.f;
            const float size = particle.endSize > 0.f
                ? particle.size + (particle.endSize - particle.size) * progress
                : particle.size;
            float alpha = 0.f;
            if ((particle.variant == 2 || particle.variant == 8) && particle.alignVelocity)
            {
                const float tailFade = progress < 0.58f ? 1.f : (1.f - (progress - 0.58f) / 0.42f);
                alpha = tailFade * particle.opacity;
            }
            else if (particle.variant == 4)
            {
                const float tailFade = progress < 0.72f ? 1.f : (1.f - (progress - 0.72f) / 0.28f);
                alpha = tailFade * particle.opacity;
            }
            else if (particle.variant == 20)
            {
                // Impact starburst flashes at peak intensity immediately, then dissipates crisply.
                const float fade = 1.f - progress;
                alpha = std::min(1.f, std::pow(fade, 1.35f) * particle.opacity);
            }
            else if ((particle.variant >= 17 && particle.variant <= 21) || particle.variant == 13)
            {
                // Keep flying fiery clash sparks blazing hot through the first half of flight before cooling.
                const float holdFade = progress < 0.42f ? 1.f : std::pow(1.f - (progress - 0.42f) / 0.58f, 1.35f);
                alpha = std::min(1.f, holdFade * particle.opacity);
            }
            else
            {
                const float fade = 1.f - progress;
                alpha = std::min(1.f, fade * fade * particle.opacity);
            }
            osg::Vec3f axis;
            float aspect = particle.aspect;
            if (particle.alignVelocity && particle.velocity.length2() > 1e-4f)
            {
                axis = particle.velocity;
                if (particle.spark || particle.variant == 13)
                    aspect *= std::clamp(particle.velocity.length() / 130.f, 0.55f, 1.35f);
            }
            else if (particle.alignDirection && particle.direction.length2() > 1e-4f)
                axis = particle.direction;
            if (particle.variant == 4 && !mCutSprayFrames.empty())
            {
                const int maxFrame = int(mCutSprayFrames.size()) - 1;
                const float exact = std::clamp(progress * float(maxFrame), 0.f, float(maxFrame));
                const int frame0 = int(exact);
                const int frame1 = std::min(maxFrame, frame0 + 1);
                const float frac = exact - float(frame0);
                if (blendFrames && frame1 != frame0 && frac > 0.01f && frac < 0.99f)
                {
                    particles[{particle.variant, frame0}].push_back(
                        {particle.position, size, alpha * (1.f - frac), axis, aspect, particle.roll, particle.color});
                    particles[{particle.variant, frame1}].push_back(
                        {particle.position, size, alpha * frac, axis, aspect, particle.roll, particle.color});
                }
                else
                {
                    particles[{particle.variant, frame0}].push_back(
                        {particle.position, size, alpha, axis, aspect, particle.roll, particle.color});
                }
            }
            else
            {
                particles[{particle.variant, -1}].push_back(
                    {particle.position, size, alpha, axis, aspect, particle.roll, particle.color});
            }
        }
        for (auto it = mBrutalParticleBatches.begin(); it != mBrutalParticleBatches.end();)
        {
            const auto pit = particles.find(it->first);
            if (pit == particles.end() || pit->second.empty())
            {
                auto& batch = it->second;
                if (batch.attached)
                {
                    mParentNode->removeChild(batch.node);
                    static_cast<BrutalParticleBatch*>(batch.node.get())->setParticles({});
                    batch.attached = false;
                }
                // Keep VBOs across adjacent animation frames and repeated
                // bursts; idle batches take no part in scene traversal.
                batch.idle += std::max(dt, 0.f);
                if (batch.idle >= 2.f)
                    it = mBrutalParticleBatches.erase(it);
                else
                    ++it;
            }
            else ++it;
        }
        for (auto& [key, points] : particles)
        {
            if (points.empty())
                continue;
            if (key.first < 0 || key.first >= kBrutalTemplateCount)
                continue;
            auto* source = mBrutalImpactTemplates[key.first].get();
            if (!source)
                continue;
            osg::StateSet* state = nullptr;
            if (key.second >= 0)
            {
                if (static_cast<std::size_t>(key.second) >= mCutSprayFrames.size())
                    continue;
                state = mCutSprayFrames[key.second].get();
            }
            else
            {
                state = source->getStateSet();
            }
            auto& batch = mBrutalParticleBatches[key];
            if (!batch.node)
            {
                batch.node = new BrutalParticleBatch(source, state, mBrutalTemplateLit[key.first]);
                batch.node->setNodeMask(Mask_ParticleSystem);
                ++mBrutalBatchBuilds;
            }
            if (!batch.attached)
                mParentNode->addChild(batch.node);
            batch.attached = true;
            batch.idle = 0.f;
            static_cast<BrutalParticleBatch*>(batch.node.get())->setParticles(points);
        }
    }

    void EffectManager::update(float dt)
    {
        // Build and enqueue GPU resources during scene setup, before the first hit.
        prewarmBrutalImpacts();
        for(const auto& request:mPendingCutBlood)
            spawnBrutalImpact(request.kind,request.position,request.direction,request.intensity,false);
        mPendingCutBlood.clear();
        mBrutalParticles.erase(std::remove_if(mBrutalParticles.begin(), mBrutalParticles.end(),
            [this, dt](BrutalParticle& particle) {
                particle.age += dt;
                if (!Settings::game().mBrutalEnabled || (particle.spark ? !Settings::game().mBrutalSparkEffects : !Settings::game().mBrutalBloodEffects) || particle.age >= particle.life)
                {
                    return true;
                }
                particle.velocity.z() -= particle.gravity * dt;
                if (particle.drag > 0.f)
                    particle.velocity *= std::exp(-particle.drag * dt);
                particle.position += particle.velocity * dt;
                particle.roll += particle.rollRate * dt;
                return false;
            }), mBrutalParticles.end());
        updateBrutalParticleBatches(dt);

        mEffects.erase(std::remove_if(mEffects.begin(), mEffects.end(),
                           [dt, this](Effect& effect) {
                               bool remove = false;
                               effect.mAnimTime->addTime(dt);
                               if (effect.mAnimTime->getTime() >= effect.mMaxControllerLength)
                               {
                                   if (effect.mLoop)
                                   {
                                       float remainder = effect.mAnimTime->getTime() - effect.mMaxControllerLength;
                                       effect.mAnimTime->resetTime(remainder);
                                   }
                                   else
                                   {
                                       mParentNode->removeChild(effect.mTransform);
                                       remove = true;
                                   }
                               }

                               return remove;
                           }),
            mEffects.end());
    }

    void EffectManager::clear()
    {
        mPendingCutBlood.clear();
        for (const auto& [key, batch] : mBrutalParticleBatches)
            if (batch.attached)
                mParentNode->removeChild(batch.node);
        mBrutalParticleBatches.clear();
        mBrutalParticles.clear();

        for (const auto& effect : mEffects)
        {
            mParentNode->removeChild(effect.mTransform);
        }
        mEffects.clear();
    }

}
