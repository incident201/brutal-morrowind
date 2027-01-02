#include "liquidrenderer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <numbers>

#include <osg/BlendFunc>
#include <osg/GLExtensions>
#include <osg/Geometry>
#include <osg/Group>
#include <osg/Program>
#include <osg/Texture2D>
#include <osg/VertexAttribDivisor>
#include <osgUtil/CullVisitor>
#include <osgUtil/IncrementalCompileOperation>

#include <components/liquid/projection.hpp>
#include <components/liquid/visibility.hpp>
#include <components/misc/constants.hpp>
#include <components/resource/scenemanager.hpp>
#include <components/sceneutil/color.hpp>
#include <components/sceneutil/depth.hpp>
#include <components/sceneutil/glextensions.hpp>
#include <components/sceneutil/lightmanager.hpp>
#include <components/shader/shadermanager.hpp>

#include "vismask.hpp"

namespace MWRender
{
    namespace
    {
        using namespace Liquid;
        using Clock = std::chrono::steady_clock;
        constexpr float pi = std::numbers::pi_v<float>;
        constexpr float meter = Constants::UnitsPerMeter;

        // The particle lists and the resolved scene buffers belong to the
        // player's camera. Skip auxiliary views, including water reflections.
        struct MainViewOnly final : osg::NodeCallback
        {
            void operator()(osg::Node* node, osg::NodeVisitor* visitor) override
            {
                auto* cull = visitor->asCullVisitor();
                const auto* camera = cull ? cull->getCurrentCamera() : nullptr;
                if (!camera || camera->getName() == Constants::SceneCamera)
                    traverse(node, visitor);
            }
        };

        double elapsed(Clock::time_point start)
        {
            return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
        }

        // R = edge coverage, G = glint, B = soft mist. One small shared mask,
        // sampled on the GPU with no texture fetch on the main drop mesh.
        osg::ref_ptr<osg::Texture2D> makeMask()
        {
            constexpr int side = 64;
            osg::ref_ptr<osg::Image> image = new osg::Image;
            image->allocateImage(side, side, 1, GL_RGBA, GL_UNSIGNED_BYTE);
            for (int y = 0; y < side; ++y)
                for (int x = 0; x < side; ++x)
                {
                    const float u = 2 * (x + .5f) / side - 1, v = 2 * (y + .5f) / side - 1;
                    const float d = std::sqrt(u * u + v * v);
                    auto* texel = image->data(x, y);
                    const float glint = std::exp(-13.f * ((u + .34f) * (u + .34f) + (v - .14f) * (v - .14f)));
                    texel[0] = 255 * std::clamp((.98f - d) * 4.f, 0.f, 1.f);
                    texel[1] = 255 * std::min(1.f, glint + .38f * std::exp(-82.f * (d - .72f) * (d - .72f)));
                    texel[2] = 255 * std::pow(std::max(0.f, 1.f - d * d), 3.f);
                    texel[3] = 255;
                }
            osg::ref_ptr<osg::Texture2D> texture = new osg::Texture2D(image);
            texture->setFilter(osg::Texture::MIN_FILTER, osg::Texture::LINEAR_MIPMAP_LINEAR);
            texture->setFilter(osg::Texture::MAG_FILTER, osg::Texture::LINEAR);
            texture->setWrap(osg::Texture::WRAP_S, osg::Texture::CLAMP_TO_EDGE);
            texture->setWrap(osg::Texture::WRAP_T, osg::Texture::CLAMP_TO_EDGE);
            return texture;
        }

        osg::Vec4f optics(const Simulation& sim, const Material& m, Layer layer, float age, float extra)
        {
            const bool glow = sim.options.layerOverride.value_or(layer) == Layer::Glow;
            return { m.gloss, m.emission, glow ? m.layerIntensity * std::max(0.f, 1 - age / m.layerLife) : 0.f, extra };
        }

        // Mesh vertices live at the origin. Cull against the combined world extent instead.
        struct Bounds final : osg::Drawable::ComputeBoundingBoxCallback
        {
            osg::BoundingBox box;
            osg::BoundingBox computeBound(const osg::Drawable&) const override { return box; }
        };

        // One draw per nonempty pass. The fallback expands quads into the same
        // four attribute streams and never allocates a node per instance.
        struct Batch
        {
            osg::ref_ptr<osg::Geometry> mesh = new osg::Geometry;
            osg::ref_ptr<osg::DrawElementsUShort> indices = new osg::DrawElementsUShort(GL_TRIANGLES);
            std::array<osg::ref_ptr<osg::DrawElementsUShort>, 3> sphereLevels;
            osg::ref_ptr<osg::Vec3Array> positions = new osg::Vec3Array;
            osg::ref_ptr<osg::Vec4Array> offsets = new osg::Vec4Array, colors = new osg::Vec4Array,
                                         axes = new osg::Vec4Array, props = new osg::Vec4Array;
            osg::ref_ptr<Bounds> bounds = new Bounds;
            bool instanced;

            Batch(osg::Program* program, bool instances, const char* name, unsigned capacity)
                : instanced(instances)
            {
                mesh->setName(name);
                // Only write detached snapshots, just as in BrutalParticleBatch.
                // Each published frame stays immutable through draw. DYNAMIC
                // would block the next update on the entire transparent bin
                // in DrawThreadPerContext, even for one visible droplet.
                mesh->setDataVariance(osg::Object::STATIC);
                mesh->setUseDisplayList(false);
                mesh->setUseVertexBufferObjects(true);
                mesh->setComputeBoundingBoxCallback(bounds);
                mesh->setVertexArray(positions);
                mesh->addPrimitiveSet(indices);
                auto* state = mesh->getOrCreateStateSet();
                state->setAttributeAndModes(program);
                state->setAttributeAndModes(new osg::BlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA));
                state->setAttributeAndModes(new SceneUtil::AutoDepth(osg::Depth::LEQUAL, 0, 1, false));
                state->setRenderingHint(osg::StateSet::TRANSPARENT_BIN);
                unsigned index = 6;
                for (auto* values : { offsets.get(), colors.get(), axes.get(), props.get() })
                {
                    values->reserve(capacity);
                    mesh->setVertexAttribArray(index, values, osg::Array::BIND_PER_VERTEX);
                    if (instanced)
                        state->setAttribute(new osg::VertexAttribDivisor(index, 1));
                    ++index;
                }
                if (!instanced)
                    positions->reserve(capacity);
            }

            void reserveBuffers(unsigned indexCount, unsigned extraAttributes = 0)
            {
                // Keep GL allocations stable as new instances and clipped
                // triangles arrive. OSG uploads just the populated ranges.
                auto* vertices = mesh->getOrCreateVertexBufferObject();
                vertices->getProfile()._size = positions->capacity() * sizeof(Vec)
                    + offsets->capacity() * (4 + extraAttributes) * sizeof(osg::Vec4f);
                if (!instanced)
                {
                    indices->reserve(indexCount);
                    mesh->getOrCreateElementBufferObject()->getProfile()._size = indexCount * sizeof(unsigned short);
                }
            }

            void measure(BufferUsage& bytes, bool visible) const
            {
                const bool live = visible && mesh->getNodeMask();
                bytes.add(live, *positions, *indices, *offsets, *colors, *axes, *props);
                for (const auto& level : sphereLevels)
                    if (level && level != indices)
                        bytes.add(false, *level);
            }

            void triangle(unsigned a, unsigned b, unsigned c)
            {
                indices->push_back(a);
                indices->push_back(b);
                indices->push_back(c);
            }

            void sphere()
            {
                constexpr unsigned sides = 24, rings = 16;
                mesh->getOrCreateStateSet()->setMode(GL_CULL_FACE, osg::StateAttribute::ON);
                for (unsigned r = 0; r <= rings; ++r)
                {
                    const float elev = (float(r) / rings - .5f) * pi;
                    for (unsigned i = 0; i < sides; ++i)
                    {
                        const float angle = 2 * pi * i / sides;
                        positions->push_back(
                            { std::cos(angle) * std::cos(elev), std::sin(angle) * std::cos(elev), std::sin(elev) });
                    }
                }
                // Reuse subsets of the same sphere. A single index stream
                // preserves the back-to-front order of the entire batch.
                for (unsigned level = 0; level < sphereLevels.size(); ++level)
                {
                    if (level != 0)
                        indices = new osg::DrawElementsUShort(GL_TRIANGLES);
                    sphereLevels[level] = indices;
                    const unsigned step = 1u << level;
                    const unsigned stride = level + 1;
                    const unsigned next = sides * step;
                    for (unsigned r = 0; r < rings; r += step)
                        for (unsigned i = 0; i < sides; i += stride)
                        {
                            const unsigned a = r * sides + i, b = r * sides + (i + stride) % sides;
                            if (r > 0)
                                triangle(a, b, a + next);
                            if (r + step < rings)
                                triangle(b, b + next, a + next);
                        }
                }
                indices = sphereLevels.front();
            }

            void selectSphere(float largestRadius, unsigned& level)
            {
                if (!instanced || offsets->empty())
                    return;
                // Allow about a pixel of silhouette error, approaching two
                // in dense clouds. A close-up always keeps the detailed mesh.
                const float crowd = std::clamp((float(offsets->size()) - 96.f) / 320.f, 0.f, 1.f);
                largestRadius /= 1.f + .85f * crowd;
                // Share hysteresis across the three rotating snapshots.
                level = largestRadius > (level == 0 ? 26.f : 32.f) ? 0u
                    : largestRadius > (level == 2 ? 11.f : 8.f)    ? 1u
                                                                   : 2u;
                if (indices != sphereLevels[level])
                {
                    indices = sphereLevels[level];
                    mesh->setPrimitiveSet(0, indices);
                }
            }

            void quad()
            {
                const auto first = static_cast<unsigned>(positions->size());
                positions->push_back({ -1, -1, 0 });
                positions->push_back({ 1, -1, 0 });
                positions->push_back({ 1, 1, 0 });
                positions->push_back({ -1, 1, 0 });
                triangle(first, first + 1, first + 2);
                triangle(first, first + 2, first + 3);
            }

            void begin()
            {
                if (!instanced)
                {
                    positions->clear();
                    indices->clear();
                }
                offsets->clear();
                colors->clear();
                axes->clear();
                props->clear();
                bounds->box.init();
            }

            void instance(const Vec& origin, float size, const osg::Vec4f& color, const osg::Vec4f& axis,
                const osg::Vec4f& material, float extent)
            {
                if (!instanced)
                    quad();
                for (unsigned i = 0; i < (instanced ? 1u : 4u); ++i)
                {
                    offsets->push_back(osg::Vec4f(origin, size));
                    colors->push_back(color);
                    axes->push_back(axis);
                    props->push_back(material);
                }
                bounds->box.expandBy(osg::BoundingSphere(origin, extent));
            }

            void vertex(const Vec& p, const Vec& normal, const osg::Vec4f& color, const osg::Vec4f& material,
                float radius = 0, float coverage = 1, const Vec& coordinates = {})
            {
                positions->push_back(p);
                offsets->push_back(osg::Vec4f(coordinates, coverage));
                axes->push_back(osg::Vec4f(normal, radius));
                colors->push_back(color);
                props->push_back(material);
                bounds->box.expandBy(p);
            }

            unsigned finish(LiquidRenderStats& stats)
            {
                // Skip the alpha-clipped postpass. Its replacement shader
                // does not apply the instance transform or the wet footprint.
                mesh->setNodeMask(offsets->empty() ? 0u : unsigned(Mask_ParticleSystem));
                if (offsets->empty())
                    return 0;
                offsets->dirty();
                colors->dirty();
                axes->dirty();
                props->dirty();
                unsigned bytes = offsets->size() * sizeof(osg::Vec4f) * 4;
                if (instanced)
                    indices->setNumInstances(static_cast<int>(offsets->size()));
                else
                {
                    positions->dirty();
                    indices->dirty();
                    bytes += positions->size() * sizeof(Vec) + indices->size() * sizeof(unsigned short);
                }
                mesh->dirtyBound();
                ++stats.batches;
                if (indices->getMode() == GL_TRIANGLES)
                    stats.triangles += indices->size() / 3 * (instanced ? offsets->size() : 1);
                return bytes;
            }
        };
        constexpr unsigned tubeSides = 8, tubeRings = 5, petals = 48, crownRings = 5;
        constexpr unsigned sheetCapacity
            = (Limits::links + Limits::sources) * tubeSides * tubeRings + Limits::crowns * petals * crownRings;
        static_assert(sheetCapacity < 65536);

        void joinRings(Batch& b, unsigned first, unsigned count)
        {
            for (unsigned j = 0; j < count; ++j)
            {
                const auto a = first + j, c = first + (j + 1) % count;
                b.triangle(a, c, a + count);
                b.triangle(a + count, c, c + count);
            }
        }

        // Return how much of each stream packet is already covered by this
        // connection. An isolated end keeps its cap as the neck breaks.
        float neck(Batch& b, const Simulation& sim, const Drop& a, const Vec& end, const Drop* next, float life,
            float limit, bool stream, const Visibility& view, LensBudget& lenses)
        {
            Vec dir(end - Vec(a.position));
            const float length = dir.normalize();
            const float extent = length * .5f + 1.5f * (next ? std::max(a.size, next->size) : a.size);
            if (length < .1f || !view.intersects(end - dir * (length * .5f), extent))
                return 0.f;
            const float size = next ? std::min(a.size, next->size) : a.size;
            const float endAge = next ? next->age : 0.f;
            const Vec side = perpendicular(dir);
            const auto tangent = [&](const Drop& d) { return stream && d.axis * dir < -.72f ? -d.axis : dir; };
            const Vec first = tangent(a), last = next ? tangent(*next) : dir;
            const auto& m = *a.material;
            const float necking = std::sqrt(life * std::max(0.f, 1 - length / limit));
            const osg::Vec4f tint(m.color, m.opacity * std::min(1.f, life * 4.f));
            const auto props = optics(sim, m, a.layer, a.age, stream ? 1.f : 0.f);
            const float distance = std::min(view.depth(a.position), view.depth(end));
            const float width = view.pixels(.59f * size, distance);
            const bool lens = stream && lenses.claim(width, width + .5f * view.pixels(length, distance), tint.a());
            const float phase = stream ? std::fmod(sim.time() * 38., 2. * pi) : 0.f;
            const float ripple = stream ? m.deformation * (1.f - .8f * m.viscosity) : 0.f;
            for (unsigned i = 0; i < tubeRings; ++i)
            {
                const unsigned base = b.positions->size();
                const float f = float(i) / (tubeRings - 1);
                const Vec p = i + 1 == tubeRings ? end : Vec(a.position) + dir * (length * f);
                Vec axis = first + (last - first) * f;
                axis.normalize();
                Vec up = axis ^ side;
                up.normalize();
                const Vec right = up ^ axis;
                const float h = 2 * f - 1;
                // Evaluate the travelling modulation in continuous material
                // time so the two ends of adjacent segments agree.
                const float wave = phase - std::lerp(a.age, endAge, f) * 55.f;
                const float body = 1.f + ripple * (.18f * std::sin(wave) + .09f * std::sin(wave * 2.f));
                const float tilt = ripple * .21f * (std::cos(wave) + .71f * std::cos(wave * 2.f));
                const float radius = stream ? body * std::lerp(a.size, next ? next->size : size, f)
                        * std::lerp(.13f + .43f * necking, .52f, h * h)
                                            : size * .62f * (.23f + .77f * necking + h * h * .26f);
                for (unsigned j = 0; j < tubeSides; ++j)
                {
                    const float t = j * (2 * pi / tubeSides);
                    const Vec radial = right * std::cos(t) + up * std::sin(t);
                    b.vertex(p + radial * radius, radial - axis * (tilt + h * (stream ? .04f : .22f)), tint, props,
                        lens ? radius : 0.f);
                }
                if (i)
                    joinRings(b, base - tubeSides, tubeSides);
            }
            return std::clamp(3.f * necking - .8f, 0.f, 1.f);
        }

        // Use the ordinary crown budget for a spill in free fall. Each
        // swept portion carries a curved strip of the sheet. Its leading
        // edge follows the actual trajectory and falls to the actual hit.
        void overflow(Batch& b, const Simulation& sim, const Crown& c, const Visibility& view,
            std::array<float, Limits::drops>& connections, float age)
        {
            constexpr unsigned columns = petals / Limits::lobes;
            static_assert(petals / Crown::maxParts >= 4);
            const unsigned across = std::min(columns, petals / c.lobeCount);
            const auto ease = [](float x) {
                const float f = std::clamp(x, 0.f, 1.f);
                return f * f * (3.f - 2.f * f);
            };
            const auto& m = *c.material;
            const auto props = optics(sim, m, c.layer, age, c.carrierVelocity ? -1.375f : -1.25f);
            const float feed = ease(age / std::max(.08f, .63f * c.collapse));
            const float detach = ease((age - .48f * c.collapse) / std::max(.15f, c.life - c.collapse));
            const float t = age / c.life;
            const float free = ease((t - .77f) / .23f);
            const float expansion = std::sqrt(feed);
            const float mean = c.size / std::cbrt(float(c.lobeCount));
            const Vec origin = c.point + c.carrierVelocity.value_or(Vec{}) * std::min(age, .05f);
            const osg::Vec4f tint(m.color, m.opacity);
            constexpr std::array<float, crownRings> path{ 0.f, .34f, .72f, .94f, 1.f };
            for (unsigned i = 0; i < c.lobeCount; ++i)
            {
                const auto& lobe = c.lobes[i];
                const auto* d = sim.find(lobe.drop);
                if (d)
                {
                    // A sheet shed from the side of a moving body has a
                    // thicker leading bead after the neck stretches out.
                    const float bead = c.carrierVelocity ? .34f * ease((t - .06f) / .16f) : 0;
                    connections[d - sim.drops().data()] = 2.f - std::lerp(bead, 1.f, free);
                }
                else if (lobe.impactAge < 0 || age > lobe.impactAge + .09f)
                    continue;
                const Vec front = d ? Vec(d->position - osg::Vec3d(origin)) : lobe.landing - origin;
                const float fade = (1.f - free) * (d ? 1.f : 1.f - ease((age - lobe.impactAge) / .09f));
                const float r = d ? d->size : mean;
                const float flight = d ? age : lobe.impactAge;
                const float head = .5f * Constants::GravityUnits * m.gravity * flight * flight;
                // Include transverse curl and the top of the falling arc.
                if (!view.intersects(origin, 1.4f * front.length() + 2.4f * r + .25f * head))
                    continue;
                const float z = front * c.normal;
                Vec dir = front - c.normal * z;
                const float distance = dir.normalize();
                if (distance < .001f)
                    continue;
                const Vec side = c.normal ^ dir;
                const float phase = float(mix(i + c.seed) & 255) * (2 * pi / 256);
                const float breadth = c.carrierVelocity ? std::min(r * 2.2f, .45f * distance + .84f * r)
                                                        : std::min(r * 3.2f, .57f * distance + .35f * r);
                const float lip = z - (d ? .60f * r : 0);
                const float strength = fade * ease(3 * feed);
                const unsigned start = b.positions->size();
                std::array<std::array<Vec, crownRings>, columns> points;
                for (unsigned j = 0; j < across; ++j)
                {
                    const float u = 2.f * j / (across - 1) - 1;
                    const float bend = std::sin(phase + 2.4f * u - 1.7f * t);
                    const float length = 1.02f - .08f * u * u + .13f * bend;
                    const float span = .08f + (.53f + .18f * bend) * detach;
                    for (unsigned k = 0; k < crownRings; ++k)
                    {
                        const float q = std::lerp(span, 1.f, path[k]);
                        const float roll = std::sin(phase + 2.2f * u - 4.1f * q + 2.1f * t);
                        const float width = breadth * (.26f + q * .83f) * (1.f + .14f * roll);
                        const float curl = .35f * bend + .26f * roll - .29f * u * u + (k == 3 ? .12f : 0.f);
                        const float height = q * (lip + r * curl);
                        const Vec arc(0, 0, head * q * (1.f - q));
                        points[j][k] = (dir * (distance * q * length) + side * (width * u) + c.normal * height + arc)
                            * expansion;
                    }
                }
                for (unsigned j = 0; j < across; ++j)
                {
                    const auto& strip = points[j];
                    const float u = 2.f * j / (across - 1) - 1;
                    for (unsigned k = 0; k < crownRings; ++k)
                    {
                        const Vec along = strip[std::min(k + 1, crownRings - 1)] - strip[k ? k - 1 : 0];
                        const Vec width = points[std::min(j + 1, across - 1)][k] - points[j ? j - 1 : 0][k];
                        Vec normal = along ^ width;
                        if (normal.normalize() == 0)
                            normal = c.normal;
                        b.vertex(origin + strip[k], normal, tint, props, 0, strength, { u, path[k], phase + t });
                        if (j && k)
                        {
                            const unsigned n = start + j * crownRings + k;
                            b.triangle(n - crownRings - 1, n - crownRings, n);
                            b.triangle(n - crownRings - 1, n, n - 1);
                        }
                    }
                }
            }
        }

        void crown(Batch& b, const Simulation& sim, const Crown& c, const Visibility& view,
            std::array<float, Limits::drops>& connections)
        {
            const float age = std::clamp(float(sim.time() - c.birth), 0.f, c.life);
            if (c.overflow)
                return overflow(b, sim, c, view, connections, age);
            const float t = age / c.life;
            const float wave = std::sin(t * pi);
            const Vec side = perpendicular(c.normal), up = c.normal ^ side;
            const auto& m = *c.material;
            const auto props = optics(sim, m, c.layer, age, -1);
            // A falling body feeds the sheet from a small contact patch.
            // A directly emitted burst already starts at the surface.
            const float feed = c.collapse > 0 ? std::min(1.f, age * 2.8f / c.collapse) : 1.f;
            const float growth
                = c.size * (.16f + .84f * std::sqrt(feed) + .93f * wave) + c.speed * age * (1 - .45f * t);
            float extent = .09f + growth * 2.2f + c.drift.length() * age;
            // A large spill has several independently swept leading edges.
            // Render their common envelope instead of a ring of spheres.
            // Portions still in flight after it tears regain their own mesh.
            std::array<Vec, Crown::maxParts> front;
            Vec centre;
            const float carried = c.lobeCount ? std::clamp(age / std::max(.10f, c.collapse), 0.f, 1.f) : 0.f;
            for (unsigned i = 0; i < c.lobeCount; ++i)
            {
                const auto& lobe = c.lobes[i];
                const auto* d = sim.find(lobe.drop);
                front[i] = d ? Vec(d->position - osg::Vec3d(c.point)) : lobe.landing - c.point;
                centre += front[i];
                extent = std::max(extent, front[i].length() + 2 * c.size);
                if (d)
                    connections[d - sim.drops().data()] = 1.f + std::clamp((1.f - t) * 4.5f, 0.f, 1.f);
            }
            if (!view.intersects(c.point, extent))
                return;
            if (c.lobeCount)
            {
                centre /= float(c.lobeCount);
                centre -= c.normal * (centre * c.normal);
            }
            const float offset = float(c.seed % 127) * (.037f * pi);
            const unsigned start = b.positions->size();
            // The liquid first spreads into a thin skin. Its centre drains
            // into the footprint while a thicker, uneven lip rises and opens
            // along the low parts of the rim. Never tear the entire disc
            // along the edges of the triangles.
            const float fill = c.collapse > 0 ? 0 : std::max(0.f, 1.f - t * 4.f);
            // On open water the sheet rises from a hollow rim. Keep the
            // centre clear so the receiver's waves remain visible through it.
            const float root = c.water ? .42f + .18f * t : .018f + (.64f - .16f * m.viscosity) * t * t;
            // Once the descending body has flattened, the moving crest
            // belongs to the terrain film. Do not leave a second flat disc.
            const float settling = std::clamp((t - .30f) / .40f, 0.f, 1.f);
            const float fade = std::min(1.f, (1.f - t) * 3.f) * std::min(1.f, 3 * feed)
                * (1.f - carried * settling * settling * (3 - 2 * settling));
            if (fade <= .001f)
                return;
            const float thickness = c.size * (1.f - t) * (.1f + .57f * fill);
            Vec drift = c.drift * (age * (1.f - .42f * t));
            // At grazing incidence keep the attached edge from folding back
            // over the contact point. Separated drops keep their full drift.
            drift *= std::min(1.f, growth * .51f / std::max(.001f, drift.length()));

            std::array<float, petals> heights, coverage;
            std::array<std::array<Vec, crownRings>, petals> sheet;
            for (unsigned j = 0; j < petals; ++j)
                heights[j] = float(mix(c.seed + j) & 1023) / 1023.f;
            const std::array<float, crownRings> alpha{ 0.f, .27f + .41f * fill - .18f * carried, .60f - .22f * carried,
                1.f, 0.f };
            for (unsigned j = 0; j < petals; ++j)
            {
                const float angle = j * (2 * pi / petals) + offset;
                const Vec radial = side * std::cos(angle) + up * std::sin(angle);
                const float noise = .375f * heights[j]
                    + .25f * (heights[(j + 1) % petals] + heights[(j + petals - 1) % petals])
                    + .0625f * (heights[(j + 2) % petals] + heights[(j + petals - 2) % petals]);
                const float crest = std::clamp(
                    .015f + noise + .15f * std::sin(angle * 5 + offset) + .12f * std::cos(angle * 7 - offset), 0.f,
                    1.f);
                const float radius = growth * (.85f + .24f * noise + .09f * std::cos(angle * 3 + offset));
                const float lift
                    = wave * growth * (c.water ? .30f + 1.06f * crest * crest : .12f + .77f * crest * crest);
                Vec reach = radial * radius + drift;
                float height = lift;
                if (carried > 0)
                {
                    // Measure support in this direction from the displaced
                    // centre. Landing points collapse the corresponding lip.
                    float width = .20f * c.size;
                    float raised = 0;
                    for (const Vec& p : std::span(front).first(c.lobeCount))
                    {
                        const float along = (p - centre) * radial + .32f * c.size;
                        if (along > width)
                        {
                            width = along;
                            raised = p * c.normal;
                        }
                    }
                    // The ballistic tips can return to the ground before
                    // the compressed body has finished feeding the rim.
                    // Pass that rim outwards into the projected wave.
                    width = std::max(width, c.size * (1.1f + 1.65f * t));
                    const Vec target = centre + radial * (width * (.87f + .22f * noise + .12f * crest));
                    reach += (target - reach) * carried;
                    height = std::lerp(lift, std::max(0.f, raised) * (.58f + .57f * crest) + .18f * lift, carried);
                }
                const float foot = root * (1.13f - .32f * crest);
                auto& strip = sheet[j];
                strip[0] = reach * foot + c.normal * (.065f + thickness);
                strip[1] = reach * std::lerp(foot, .86f, .48f)
                    + c.normal * (.075f + thickness * .78f + (.08f + .39f * carried) * height);
                strip[2] = reach * .82f + c.normal * (.10f + thickness * .60f + (.36f + .49f * carried) * height);
                strip[3] = reach * (.90f + .10f * crest) + c.normal * (.1f + thickness * .45f + .92f * height);
                strip[4] = strip[3] + radial * (.052f * radius) + c.normal * ((.08f - .55f * carried) * height);
                coverage[j] = std::clamp(2.3f + 2.5f * crest - t * (4.7f - 1.4f * carried), 0.f, 1.f);
            }
            for (unsigned j = 0; j < petals; ++j)
            {
                const unsigned prev = (j + petals - 1) % petals;
                const unsigned next = (j + 1) % petals;
                const auto& strip = sheet[j];
                const float strength = fade * coverage[j];
                for (unsigned i = 0; i < crownRings; ++i)
                {
                    const Vec across = sheet[next][i] - sheet[prev][i];
                    const Vec along = strip[std::min(i + 1, crownRings - 1)] - strip[i ? i - 1 : 0];
                    Vec normal = along ^ across;
                    normal.normalize();
                    b.vertex(c.point + strip[i], normal, osg::Vec4f(m.color, m.opacity), props, 0, strength * alpha[i]);
                    if (i)
                    {
                        const unsigned k = start + j * crownRings + i;
                        const unsigned n = start + next * crownRings + i;
                        b.triangle(k - 1, k, n);
                        b.triangle(k - 1, n, n - 1);
                    }
                }
            }
        }

        void coatings(Batch& b, const Simulation& sim, const Visibility& view, LiquidRenderStats& stats)
        {
            for (const auto& film : sim.coatings())
            {
                if (!view.intersects(film.point, film.size * 2.4f)
                    || view.pixels(film.size, view.depth(film.point)) < 2)
                    continue;
                const auto vertices = film.binding->vertices();
                const auto indices = film.binding->indices();
                if (vertices.empty() || vertices.size() + b.positions->size() > sheetCapacity
                    || indices.size() + b.indices->size() > 6 * sheetCapacity)
                    continue;
                const auto& m = *film.material;
                const float phase = (mix(film.seed) >> 8) * (2 * pi / 16777216.f);
                const float age = float(sim.time() - film.birth) / (1 + 1.8f * m.viscosity);
                auto state = optics(sim, m, film.layer, float(sim.time() - film.wetted), -2 - phase);
                // Pigment survives a matte finish. The independent layer
                // may stay visible after the wet highlight has dried.
                const float wet = film.moisture(sim.time());
                const float coverage = film.coverage() * std::max(wet * (.75f + .15f * m.wetness), state.z());
                if (coverage <= .005f)
                    continue;
                state.x() *= m.wetness * wet;
                state.y() *= wet;
                const osg::Vec4f tint(m.color, m.opacity);
                const unsigned base = b.positions->size();
                for (const auto& v : vertices)
                {
                    b.vertex(v.position, v.normal, tint, state, coverage);
                    // The common culling bound is in world space. Keep the
                    // translation out of the float vertex transform so that
                    // the visible mesh and its film agree in distant cells.
                    b.positions->back() = view.relative(v.position);
                    b.offsets->back().set(v.uvw.x(), v.uvw.y(), v.uvw.z(), age);
                }
                for (auto index : indices)
                    b.indices->push_back(static_cast<unsigned short>(base + index));
                stats.skinVertices += vertices.size();
            }
        }

        struct Order
        {
            float depth;
            unsigned index;
        };
        bool backToFront(const Order& a, const Order& b)
        {
            return a.depth > b.depth;
        }

        float nearFade(const Visibility& view, float depth, float size)
        {
            return std::clamp((depth - view.nearClip) / std::max(1.f, size * 2.f), 0.f, 1.f);
        }
    }

    struct LiquidRenderer::Frame
    {
        osg::ref_ptr<osg::Group> root = new osg::Group;
        Batch drops, sheet, spray, wet;
        std::unique_ptr<Batch> debug;
        osg::ref_ptr<osg::Vec4Array> impacts = new osg::Vec4Array;
        osg::ref_ptr<osg::Vec4Array> ageing = new osg::Vec4Array;
        osg::ref_ptr<osg::Vec4Array> joins = new osg::Vec4Array;
        osg::ref_ptr<osg::Vec4Array> channel = new osg::Vec4Array;
        osg::ref_ptr<osg::Image> profileData = new osg::Image;
        unsigned profiles = 0;
        osg::ref_ptr<osg::Vec4Array> coverA = new osg::Vec4Array, coverB = new osg::Vec4Array,
                                     film = new osg::Vec4Array;
        osg::ref_ptr<osg::Uniform> time = new osg::Uniform("liquidTime", 0.f);
        osg::ref_ptr<osg::Uniform> layer = new osg::Uniform("liquidLayer", -1.f);
        osg::ref_ptr<osg::Uniform> refraction = new osg::Uniform("liquidRefraction", true);
        osg::ref_ptr<osg::Uniform> reflection = new osg::Uniform("liquidReflection", true);
        Id wetRevision = 0;
        std::vector<Order> ordered;
        std::vector<Vec> sprayPoints;

        std::array<osg::Vec4Array*, 6> filmAttributes() const
        {
            return { ageing.get(), coverA.get(), coverB.get(), film.get(), joins.get(), channel.get() };
        }

        explicit Frame(const LiquidRenderer& renderer)
            : drops(renderer.mDropProgram, renderer.mStats.instanced, "Liquid drops",
                Limits::drops * (renderer.mStats.instanced ? 1 : 4))
            , sheet(renderer.mSheetProgram, false, "Liquid sheets", sheetCapacity)
            , spray(renderer.mSprayProgram, renderer.mStats.instanced, "Liquid spray",
                  (Limits::fine + Limits::mist) * (renderer.mStats.instanced ? 1 : 4))
            , wet(renderer.mWetProgram, false, "Wet surfaces", Limits::decalVertices)
        {
            root->setName("Liquid");
            root->setNodeMask(Mask_Effect);
            root->addCullCallback(new MainViewOnly);
            root->addCullCallback(new SceneUtil::LightListCallback);
            // PerViewUniformStateUpdater binds the main camera's resolved
            // opaque buffers for this traversal, including after a resize.
            auto* sceneState = root->getOrCreateStateSet();
            sceneState->addUniform(new osg::Uniform("opaqueDepthTex", renderer.mOpaqueDepthUnit));
            sceneState->addUniform(new osg::Uniform("opaqueColorTex", renderer.mOpaqueColorUnit));
            sceneState->addUniform(refraction);
            if (drops.instanced)
            {
                drops.sphere();
                spray.quad();
                impacts->reserve(Limits::drops);
                drops.mesh->setVertexAttribArray(10, impacts, osg::Array::BIND_PER_VERTEX);
                drops.mesh->getOrCreateStateSet()->setAttribute(new osg::VertexAttribDivisor(10, 1));
            }
            drops.reserveBuffers(6 * Limits::drops, drops.instanced ? 1 : 0);
            spray.reserveBuffers(6 * (Limits::fine + Limits::mist));
            sheet.reserveBuffers(6 * sheetCapacity);
            auto* state = spray.mesh->getOrCreateStateSet();
            state->setTextureAttributeAndModes(0, renderer.mMask);
            state->addUniform(new osg::Uniform("liquidMask", 0));
            sheet.mesh->getOrCreateStateSet()->setMode(GL_CULL_FACE, osg::StateAttribute::OFF);
            static_assert(Limits::decalVertices < 65536);
            unsigned index = 10;
            for (auto* values : filmAttributes())
            {
                values->reserve(Limits::decalVertices);
                wet.mesh->setVertexAttribArray(index++, values, osg::Array::BIND_PER_VERTEX);
            }
            wet.reserveBuffers(Projection::maxIndices, filmAttributes().size());
            auto* surface = wet.mesh->getOrCreateStateSet();
            surface->addUniform(reflection);
            // A shared row per draining impact. This is measured path data,
            // sampled along one axis only, with no colour or normals baked in.
            profileData->allocateImage(FlowProfile::samples, Limits::patches, 1, GL_RGBA, GL_FLOAT);
            std::memset(profileData->data(), 0, profileData->getTotalSizeInBytes());
            osg::ref_ptr<osg::Texture2D> profileMap = new osg::Texture2D(profileData);
            profileMap->setInternalFormat(GL_RGBA16F);
            profileMap->setUnRefImageDataAfterApply(false);
            profileMap->setFilter(osg::Texture::MIN_FILTER, osg::Texture::LINEAR);
            profileMap->setFilter(osg::Texture::MAG_FILTER, osg::Texture::LINEAR);
            profileMap->setWrap(osg::Texture::WRAP_S, osg::Texture::CLAMP_TO_EDGE);
            profileMap->setWrap(osg::Texture::WRAP_T, osg::Texture::CLAMP_TO_EDGE);
            surface->setTextureAttributeAndModes(0, profileMap);
            surface->addUniform(new osg::Uniform("liquidSections", 0));
            surface->addUniform(new osg::Uniform("sectionCoords",
                osg::Vec2f((FlowProfile::samples - 1.f) / (FlowProfile::samples * FlowProfile::reach),
                    .5f / FlowProfile::samples)));
            surface->addUniform(time);
            surface->addUniform(layer);
            surface->setMode(GL_CULL_FACE, osg::StateAttribute::ON);
            wet.mesh->setNodeMask(0);
            renderer.mTimer.attach(*drops.mesh, 0);
            renderer.mTimer.attach(*sheet.mesh, 1);
            renderer.mTimer.attach(*spray.mesh, 2);
            renderer.mTimer.attach(*wet.mesh, 3);
            for (auto* b : { &drops, &sheet, &spray, &wet })
                root->addChild(b->mesh);
            ordered.reserve(Limits::fine + Limits::mist);
            sprayPoints.reserve(Limits::fine + Limits::mist);
        }

        void fillDrops(const Simulation& sim, const Visibility& view, LiquidRenderStats& stats,
            const std::array<float, Limits::drops>& connections, LensBudget& lenses, unsigned& level)
        {
            ordered.clear();
            drops.begin();
            impacts->clear();
            const auto all = sim.drops();
            const auto beads = sim.beads();
            // Pendant and collapsing volumes are visual samples of the
            // deposit. Both use the same instances and screen budget as
            // flying drops, with priority given to the ballistic ones.
            const auto firstCap = all.size() + beads.size();
            std::array<std::optional<ImpactCap>, Limits::crowns> caps;
            std::array<std::optional<Drop>, Limits::crowns> departing;
            std::array<unsigned char, Limits::drops> replacement{};
            unsigned capCount = 0;
            unsigned changed = 0;
            if (drops.instanced && sim.options.surface)
                for (const Crown& crown : sim.crowns())
                {
                    if (crown.separation)
                    {
                        if (const auto* d = sim.find(crown.separation->drop))
                            if (auto lobe = crown.departing(*d, sim.time()))
                            {
                                // Replace the silhouette in place. Depth
                                // sorting, visibility and the lens budget
                                // all see the same single instance.
                                departing[changed] = std::move(lobe);
                                replacement[d - all.data()] = ++changed;
                            }
                    }
                    if (firstCap + capCount >= Limits::drops)
                        continue;
                    if (auto cap = crown.cap(sim.time()))
                        caps[capCount++] = std::move(cap);
                }
            const auto sample = [&](unsigned i) -> const Drop& {
                if (i < all.size())
                    return replacement[i] ? *departing[replacement[i] - 1] : all[i];
                return i < firstCap ? beads[i - all.size()] : caps[i - firstCap]->drop;
            };
            const auto size = [&](const Drop& d, unsigned i) {
                // While the rest is in the sheet, only the tip forms a
                // rounded bead. Charge just that visible part to refraction.
                if (d.kind == Kind::Drip && connections[i] > 1)
                    return d.size * (2.f - connections[i]);
                return d.kind == Kind::Stream && sim.options.surface ? d.size * std::clamp(.59f + d.age, .59f, 1.f)
                                                                     : d.size;
            };
            std::array<float, Limits::drops> opacity;
            float largest = 0;
            const auto count = std::min<std::size_t>(firstCap + capCount, Limits::drops);
            for (unsigned i = 0; i < count; ++i)
            {
                const auto& d = sample(i);
                const float z = view.depth(d.position);
                const float extent
                    = d.size * (drops.instanced ? 1.85f * std::max(d.stretch, 1.f / std::sqrt(d.stretch)) : 7.f);
                if (z <= view.nearClip || connections[i] >= 2.f || !view.intersects(d.position, extent))
                    continue;
                const float coverage
                    = i < firstCap ? std::min(1.f, 2.f - connections[i]) : caps[i - firstCap]->coverage;
                opacity[i] = d.material->opacity * std::min(1.f, (d.material->lifetime - d.age) * 9.f)
                    * nearFade(view, z, d.size) * coverage;
                if (opacity[i] > 0)
                    ordered.push_back({ z, i });
            }
            std::sort(ordered.begin(), ordered.end(), backToFront);
            // Spend the screen budget front to back while keeping exactly
            // one back-to-front instance batch for alpha blending.
            std::array<bool, Limits::drops> transmit{};
            if (drops.instanced && sim.options.refraction && sim.options.quality != Quality::Low)
            {
                for (auto it = ordered.rbegin(); it != ordered.rend(); ++it)
                {
                    const auto& d = sample(it->index);
                    if (d.material->opacity < .99f)
                        transmit[it->index] = lenses.claimDrop(
                            view.pixels(size(d, it->index), it->depth), d.stretch, opacity[it->index]);
                }
            }
            for (const auto& entry : ordered)
            {
                const auto& d = sample(entry.index);
                const auto& m = *d.material;
                stats.caps += entry.index >= firstCap;
                const float radius = size(d, entry.index);
                const float thickness = std::max(d.stretch, 1.f / std::sqrt(d.stretch));
                largest = std::max(largest, view.pixels(radius * thickness, entry.depth));
                const float phase = d.age * 24.f + float(d.seed % 127) * .049f;
                if (drops.instanced)
                {
                    if (entry.index >= firstCap)
                    {
                        const auto& cap = *caps[entry.index - firstCap];
                        impacts->push_back(osg::Vec4f(cap.support, cap.compression));
                    }
                    else
                        impacts->push_back({});
                }
                // Stretch is positive. Its sign on the GPU selects the lens
                // path without an extra attribute or a second draw.
                const osg::Vec4f axis = drops.instanced
                    ? osg::Vec4f(d.axis, transmit[entry.index] ? d.stretch : -d.stretch)
                    : osg::Vec4f(Vec(d.velocity), .06f / meter);
                drops.instance(d.position, radius, osg::Vec4f(m.color, opacity[entry.index]), axis,
                    optics(sim, m, d.layer, d.age, phase), radius * (drops.instanced ? thickness * 1.85f : 7.f));
            }
            stats.drops = ordered.size();
            drops.selectSphere(largest, level);
            stats.dropBytes = drops.finish(stats);
            if (!impacts->empty())
            {
                impacts->dirty();
                stats.dropBytes += impacts->size() * sizeof(osg::Vec4f);
            }
        }

        void fillSpray(const Simulation& sim, const Visibility& view, LiquidRenderStats& stats)
        {
            ordered.clear();
            spray.begin();
            const auto fine = sim.fine(), mist = sim.mist();
            sprayPoints.resize(fine.size() + mist.size());
            const auto particle
                = [&](unsigned i) -> const Spray& { return i < fine.size() ? fine[i] : mist[i - fine.size()]; };
            for (unsigned i = 0; i < sprayPoints.size(); ++i)
            {
                const auto& p = particle(i);
                if (sim.time() < p.birth)
                    continue;
                Vec& pos = sprayPoints[i];
                pos = p.position(sim.time());
                const float z = view.depth(pos);
                if (z > view.nearClip && view.intersects(pos, p.size * (i < fine.size() ? 7.f : 3.f)))
                    ordered.push_back({ z, i });
            }
            std::sort(ordered.begin(), ordered.end(), backToFront);
            for (const auto& entry : ordered)
            {
                const auto& p = particle(entry.index);
                const auto& m = *p.material;
                const bool fog = entry.index >= fine.size();
                const float age = std::max(0.f, float(sim.time() - p.birth));
                const float t = std::clamp(age / p.life, 0.f, 1.f);
                const float size = p.size * (fog ? 1.f + t : 1.f - .35f * t);
                const float alpha = (fog ? .19f * (1 - t) : std::min(1.f, 3.f * (1 - t))) * m.opacity
                    * nearFade(view, entry.depth, size);
                const Vec velocity = p.velocity - Vec(0, 0, m.gravity * Constants::GravityUnits * age);
                spray.instance(sprayPoints[entry.index], size, osg::Vec4f(m.color, alpha),
                    osg::Vec4f(velocity, fog ? 0.f : .74f / meter), optics(sim, m, p.layer, age, fog ? 1.f : 0.f),
                    size * (fog ? 1.5f : 7.f));
            }
            stats.billboards = ordered.size();
            stats.sprayBytes = spray.finish(stats);
        }

        void fillChannels(const Simulation& sim, std::span<const Decal> decals, LiquidRenderStats& stats)
        {
            profiles = 0;
            bool dirty = false;
            FlowProfile profile;
            for (const auto& d : decals)
            {
                if (!d.pool())
                    continue;
                auto& field = (*channel)[d.first];
                field = {};
                // A pool wrapping down a lip uses the same channel as a
                // sampled wall flow. Give both the sheet and its emerging
                // trail a common downhill basis and distance to the hinge.
                const auto& e = d.wetting;
                if (e.folded() && e.foldNormal.z() > .975f && d.normal.z() < .9f)
                {
                    Vec down = d.normal * (d.normal * e.foldNormal) - e.foldNormal;
                    down.normalize();
                    // Bound the hanging fan by the last supported sample on
                    // this face. It must not reach the next tread in advance.
                    const auto patches = sim.patches();
                    const auto it = std::ranges::find(patches, e.spot.id, &SurfacePatch::id);
                    float front = 0;
                    if (it != patches.end() && e.branch <= it->branches)
                    {
                        const auto& path = it->path(e.branch);
                        for (unsigned i = path.foldStart; i < path.count; ++i)
                        {
                            const auto& t = path.trail[i];
                            if (t.normal * e.spot.normal < .965f)
                                break;
                            front = std::max(front, (t.point - e.spot.point) * down);
                        }
                    }
                    const float stretch = d.majorRadius() / d.radius();
                    field.set(-1 - front / d.radius(), (down * d.axis) * stretch,
                        (down * (d.normal ^ d.axis)) / stretch,
                        std::max(0.f, (e.spot.point - d.centre) * down / d.radius()));
                    continue;
                }
                if (e.priorRadius > 0)
                {
                    // A free horizontal footprint has no downhill channel.
                    // Send the old radius and centre in the new UV frame.
                    field.set(0, e.priorRadius / d.majorRadius(), e.centreShift / d.majorRadius(),
                        e.priorRadius / d.minorRadius());
                    continue;
                }
                if (!d.drainage || profiles >= Limits::patches)
                    continue;
                const auto patches = sim.patches();
                const auto it = std::ranges::find(patches, d.wetting.spot.id, &SurfacePatch::id);
                if (it == patches.end() || !profile.build(*it, d, sim.time()))
                    continue;
                const auto bytes = sizeof(profile.sections);
                auto* row = profileData->data(0, profiles);
                if (std::memcmp(row, profile.sections.data(), bytes))
                {
                    std::memcpy(row, profile.sections.data(), bytes);
                    dirty = true;
                }
                field.set((profiles + .5f) / Limits::patches, profile.front, profile.speed, float(profile.arrival));
                ++profiles;
            }
            if (dirty)
            {
                profileData->dirty();
                stats.profileBytes = profileData->getTotalSizeInBytes();
            }
            stats.profiles = profiles;
        }

        void fillWet(
            const Simulation& sim, const Projection& projection, const Visibility& view, LiquidRenderStats& stats)
        {
            const auto& bounds = projection.bounds();
            if (!view.intersects(bounds))
            {
                // Keep the last published revision. When the player turns
                // back, pack only the latest state of a still flowing film.
                wet.mesh->setNodeMask(0);
                return;
            }
            time->set(float(sim.time()));
            const auto override = sim.options.layerOverride;
            layer->set(override ? (override == Layer::Glow ? 1.f : 0.f) : -1.f);
            if (wetRevision == projection.revision())
            {
                stats.profiles = profiles;
                wet.mesh->setNodeMask(Mask_ParticleSystem);
                ++stats.batches;
                stats.triangles += wet.indices->size() / 3;
                return;
            }
            const auto previous = wetRevision;
            wetRevision = projection.revision();
            // The projector has already compacted the output into dense ranges.
            // Keep each detached array at its previous size until this point.
            const auto vertices = projection.vertices();
            const auto indices = projection.indices();
            wet.bounds->box = bounds.world;
            wet.indices->resize(indices.size());
            wet.positions->resize(vertices.size());
            for (auto* values : { wet.offsets.get(), wet.axes.get(), wet.colors.get(), wet.props.get() })
                values->resize(vertices.size());
            for (auto* values : filmAttributes())
                values->resize(vertices.size());
            const auto decals = projection.decals();
            fillChannels(sim, decals, stats);
            // Reconstruct neighbouring UVs relative to the other projection.
            // Subtract the origin on the CPU to retain precision far from (0,0).
            struct Cover
            {
                Vec origin, x, y, terrainNormal;
                float phase = 0, start = 0, wetted = 0, drainage = 0;
                osg::Vec4f at(const Vec& point) const
                {
                    if (phase == 0)
                        return {};
                    Vec v = point - origin;
                    if (terrainNormal.z() != 0)
                        v *= terrainStretch(v, terrainNormal);
                    return { v * x, v * y, phase, wetted };
                }
            };
            for (unsigned i = 0; i < decals.size(); ++i)
            {
                const auto& decal = decals[i];
                const auto& e = decal.wetting;
                const auto& spot = e.spot;
                const auto& m = *spot.material;
                osg::Vec4f field;
                if (decal.pool())
                    field = (*channel)[decal.first];
                else
                {
                    if (e.index && decal.covers[0].index != Decal::none)
                    {
                        const auto& parent = decals[decal.covers[0].index];
                        if (parent.wetting.spot.id == spot.id)
                            field = (*channel)[parent.first];
                    }
                    // Track the revision of this detached snapshot. Some
                    // frames can be skipped entirely outside the frustum.
                    if (!projection.changed(decal, previous) && field == (*channel)[decal.first])
                        continue;
                }
                const auto mask = [&](unsigned index) -> Cover {
                    if (index == Decal::none)
                        return {};
                    const auto& d = decals[index];
                    // The newer pool owns the overlap. Running tips and
                    // specks always yield to an existing pool.
                    const float sign = !decal.pool() || index > i ? 1.f : -1.f;
                    const Vec x = d.axis / d.majorRadius();
                    const Vec y = (d.normal ^ d.axis) / d.minorRadius();
                    // The signed phase uses magnitudes in [1, 1 + 2pi).
                    // Encode extra travel in 1/32 m steps above that range
                    // so adjacent masks follow the same growing footprint
                    // without an extra attribute or per-frame mesh edits.
                    const float travel = std::round(32.f * std::max(0.f, d.radius() / meter - .45f));
                    return { d.centre, x, y, d.wetting.spot.surface == Surface::Terrain ? d.normal : Vec{},
                        sign * (d.phase() + 1.f + 8.f * travel), float(d.wetting.start), float(d.wetting.spot.wetted),
                        d.drainage };
                };
                const Cover a = mask(decal.covers[0].index), b = mask(decal.covers[1].index);
                const float phase = decal.phase();
                // Thin splatter beads up on the surface. Vary the contact
                // angle rather than giving every fleck a full pool's opacity.
                const float spread = e.small ? .76f + .23f * std::cos(phase * 7) : 1.f;
                const float size = spread * decal.radius();
                const float alongRadius = decal.pool() ? decal.majorRadius() : size;
                const float acrossRadius = decal.pool() ? decal.minorRadius() : size;
                const osg::Vec4f tint(m.color, m.opacity);
                // Neighbouring strips share one coordinate along the path.
                // Vary the width continuously across their common boundary.
                const float along = e.index ? float(e.index - 1) + phase : (e.small ? .72f : 1.f);
                const osg::Vec4f state(a.start, b.start, m.viscosity, along);
                const osg::Vec4f props(m.gloss, m.emission, spot.layer == Layer::Glow ? 1.f : 0.f, m.wetness);
                // A pool stores its shape phase. A trail uses this channel
                // for its initial width, negative at an interior join.
                const float shape = e.index ? (decal.continued ? -decal.startWidth : decal.startWidth) : phase;
                const osg::Vec4f ages(spot.effectiveDryTime(), m.layerLife, m.layerIntensity, shape);
                const float extent = e.index ? decal.halfLength / size : -size / meter;
                // Mean depth in world units. The optical model handles the
                // advancing front and the draining portion in the shader.
                const float depth = std::min(.012f * meter,
                    static_cast<float>(spot.volume * (meter * meter * meter * 1e-6) / (pi * size * size)));
                // A fixed floor can have a thin decorative layer without
                // collision. Encode eligibility in the sign of the depth.
                const bool floor = spot.surface == Surface::Static && decal.normal.z() >= .99f && !e.folded();
                for (unsigned j = decal.first; j < decal.first + decal.count; ++j)
                {
                    const auto& v = vertices[j];
                    (*wet.positions)[j] = v.position;
                    (*wet.colors)[j] = tint;
                    (*wet.props)[j] = props;
                    (*wet.axes)[j] = osg::Vec4f(v.normal, extent);
                    (*wet.offsets)[j].set(
                        v.uv.x() / alongRadius, v.uv.y() / acrossRadius, float(e.start), float(spot.wetted));
                    (*ageing)[j] = ages;
                    (*joins)[j].set(e.index ? (v.position - e.from) * decal.startPlane : decal.drainage,
                        e.index ? (spot.point - v.position) * decal.endPlane
                                : (floor ? -std::max(1e-6f, depth) : depth),
                        a.drainage, b.drainage);
                    (*coverA)[j] = a.at(v.position);
                    (*coverB)[j] = b.at(v.position);
                    (*film)[j] = state;
                    (*channel)[j] = field;
                }
                for (unsigned j = decal.firstIndex; j < decal.firstIndex + decal.indexCount; ++j)
                    (*wet.indices)[j] = static_cast<unsigned short>(decal.first + indices[j]);
            }
            stats.wetBytes = wet.finish(stats);
            for (auto* values : filmAttributes())
            {
                values->dirty();
                stats.wetBytes += values->getTotalDataSize();
            }
        }

        void drawDebug(const Simulation& sim, const LiquidRenderer& renderer, LiquidRenderStats& stats)
        {
            if (sim.options.debug == Liquid::Debug::Off)
            {
                if (debug)
                    debug->mesh->setNodeMask(0);
                return;
            }
            if (!debug)
            {
                debug = std::make_unique<Batch>(
                    renderer.mDebugProgram, false, "Liquid diagnostics", 2 * Limits::debugLines);
                debug->indices->setMode(GL_LINES);
                debug->reserveBuffers(2 * Limits::debugLines);
                renderer.mTimer.attach(*debug->mesh, 4);
                root->addChild(debug->mesh);
            }
            auto& b = *debug;
            b.begin();
            const auto line = [&](const Vec& a, const Vec& end, const osg::Vec4f& color) {
                if (stats.debugLines == Limits::debugLines)
                {
                    ++stats.debugLimit;
                    return;
                }
                ++stats.debugLines;
                for (const Vec& p : { a, end })
                {
                    b.indices->push_back(static_cast<unsigned short>(b.positions->size()));
                    b.vertex(p, {}, color, {});
                }
            };
            const osg::Vec4f cyan(.13f, .95f, 1, .95f), orange(1, .52f, .05f, 1), red(1, .10f, .15f, 1);
            if (sim.options.debug == Liquid::Debug::Contacts)
            {
                for (const auto& t : sim.traces())
                {
                    auto color = t.primary ? orange : cyan;
                    color.a() *= std::clamp(1 - float(sim.time() - t.time) / .55f, 0.f, 1.f);
                    line(t.from, t.to, color);
                    if (t.normal.length2() > .1f)
                        line(t.to, t.to + t.normal * (meter * .105f), red);
                }
            }
            else
            {
                for (const auto& p : sim.patches())
                {
                    const auto* m = p.material.get();
                    const float dryTime = p.effectiveDryTime();
                    const auto color = [&](double wetted) {
                        const float age = std::max(0.f, float(sim.time() - wetted));
                        const float fresh = std::max(0.f, 1.f - age / m->layerLife);
                        return osg::Vec4f(1, .49f, .08f, 1) * fresh
                            + osg::Vec4f(.08f, .75f, 1.f, std::max(.22f, 1 - age / dryTime)) * (1 - fresh);
                    };
                    const Vec u = perpendicular(p.normal), v = p.normal ^ u;
                    const Vec origin = p.point + p.normal * .32f;
                    Vec previous = origin + u * p.size;
                    for (int j = 1; j <= 20; ++j)
                    {
                        const float t = j * (2 * pi / 20);
                        const Vec next = origin + (u * std::cos(t) + v * std::sin(t)) * p.size;
                        line(previous, next, color(p.wetted));
                        previous = next;
                    }
                    Vec down = p.normal * p.normal.z() - Vec(0, 0, 1);
                    if (down.normalize() > .021f)
                    {
                        const auto tip = origin + down * p.size;
                        const auto side = (down ^ p.normal) * (.17f * p.size);
                        line(origin, tip, cyan);
                        line(tip, tip - down * (p.size * .32f) + side, cyan);
                        line(tip, tip - down * (p.size * .32f) - side, cyan);
                    }
                    for (unsigned k = 0; k <= p.branches; ++k)
                    {
                        const auto& path = p.path(k);
                        previous = origin;
                        for (unsigned i = 0; i < path.count; ++i)
                        {
                            if (i == path.foldStart && path.fold.surface != Surface::None)
                            {
                                previous = path.fold.point + path.fold.normal * .32f;
                                line(origin, previous, color(path.arrival));
                            }
                            const auto& sample = path.trail[i];
                            const Vec next = sample.point + sample.normal * .32f;
                            Vec width = (next - previous) ^ sample.normal;
                            width.normalize();
                            width *= sample.size;
                            line(previous, next, color(sample.wetted));
                            line(next - width, next + width, color(sample.wetted));
                            previous = next;
                        }
                        if (path.stop == FlowStop::Moving)
                            line(previous, previous + path.velocity * .35f, orange);
                        else
                        {
                            const bool blocked = path.stop == FlowStop::Edge || path.stop == FlowStop::Obstacle;
                            const auto c = blocked ? red : path.stop == FlowStop::Limit ? osg::Vec4f(1, 0, 1, 1) : cyan;
                            const Vec a = (u + v) * 1.5f, z = (u - v) * 1.5f;
                            line(previous - a, previous + a, c);
                            line(previous - z, previous + z, c);
                        }
                    }
                }
            }
            stats.debugBytes = b.finish(stats);
        }

        void fill(LiquidRenderer& renderer, const Simulation& sim, const Projection& projection, const Visibility& view,
            LiquidRenderStats& stats)
        {
            auto start = Clock::now();
            refraction->set(sim.options.refraction && sim.options.quality != Quality::Low);
            reflection->set(sim.options.reflection && sim.options.quality != Quality::Low);
            LensBudget lenses(sim.options);
            fillWet(sim, projection, view, stats);
            stats.wetMs = elapsed(start);
            start = Clock::now();
            std::array<float, Limits::drops> connections{};
            sheet.begin();
            if (sim.options.surface)
            {
                const auto* base = sim.drops().data();
                for (const auto& l : sim.links())
                {
                    const auto* a = sim.find(l.first);
                    const auto* z = sim.find(l.second);
                    if (!a || !z)
                        continue;
                    const float weight = neck(sheet, sim, *a, z->position, z,
                        std::clamp(1 - float(sim.time() - l.birth) / l.life, 0.f, 1.f), l.length, l.stream, view,
                        lenses);
                    if (l.stream)
                    {
                        connections[a - base] += weight;
                        connections[z - base] += weight;
                    }
                }
                for (const auto& source : sim.sources())
                    if (source.connected)
                        if (const auto* a = sim.find(source.lastDrop))
                            connections[a - base] += neck(
                                sheet, sim, *a, source.emission.position, nullptr, 1, .32f * meter, true, view, lenses);
                for (const auto& c : sim.crowns())
                    if (!c.carrierVelocity || c.overflow)
                        crown(sheet, sim, c, view, connections);
                // Briefly keep the neck between each departing drop and its
                // actual moving outlet. A fast change of pose breaks the neck.
                for (const auto& coating : sim.coatings())
                {
                    if (sheet.positions->size() + tubeSides * tubeRings > sheetCapacity)
                        break;
                    const auto& tip = coating.pose.tips[coating.lastTip];
                    if (!coating.lastDrop || tip.surface == Surface::None)
                        continue;
                    const auto* drop = sim.find(coating.lastDrop);
                    if (!drop || drop->age >= .085f)
                        continue;
                    const float length = drop->size * 5.2f;
                    if ((drop->position - osg::Vec3d(tip.point)).length2() > length * length)
                        continue;
                    auto stem = *drop;
                    stem.axis = tip.point - Vec(drop->position);
                    stem.axis.normalize();
                    neck(sheet, sim, stem, tip.point, nullptr, 1 - drop->age / .085f, length, false, view, lenses);
                }
            }
            // Deforming receivers share the remaining transient sheet budget.
            if (sim.options.decals && !sim.coatings().empty())
                coatings(sheet, sim, view, stats);
            stats.sheetBytes = sheet.finish(stats);
            drawDebug(sim, renderer, stats);
            stats.geometryMs = elapsed(start);
            start = Clock::now();
            fillDrops(sim, view, stats, connections, lenses, renderer.mSphereLevel);
            stats.lenses = lenses.count();
            stats.lensPixels = lenses.coverage();
            stats.lensLimit = lenses.skipped();
            fillSpray(sim, view, stats);
            stats.sortMs = elapsed(start);
        }
    };
    LiquidRenderer::LiquidRenderer(osg::Group& parent, Resource::SceneManager& scene)
        : mParent(&parent)
        , mMask(makeMask())
    {
        const auto& gl = SceneUtil::getGLExtensions();
        mStats.instanced
            = gl.glVertexAttribDivisor && gl.glDrawElementsInstanced && !std::getenv("BRUTAL_LIQUID_FORCE_QUADS");
        auto& shaders = scene.getShaderManager();
        mOpaqueDepthUnit = shaders.reserveGlobalTextureUnits(Shader::ShaderManager::Slot::OpaqueDepthTexture);
        mOpaqueColorUnit = shaders.reserveGlobalTextureUnits(Shader::ShaderManager::Slot::OpaqueColorTexture);
        auto layout = shaders.getProgramTemplate() ? Shader::ShaderManager::cloneProgram(shaders.getProgramTemplate())
                                                   : osg::ref_ptr<osg::Program>(new osg::Program);
        layout->addBindAttribLocation("liquidOffset", 6);
        layout->addBindAttribLocation("liquidColor", 7);
        layout->addBindAttribLocation("liquidAxis", 8);
        layout->addBindAttribLocation("liquidMaterial", 9);
        layout->addBindAttribLocation("liquidImpact", 10);
        layout->addBindAttribLocation("liquidAgeing", 10);
        layout->addBindAttribLocation("liquidCoverA", 11);
        layout->addBindAttribLocation("liquidCoverB", 12);
        layout->addBindAttribLocation("liquidFilm", 13);
        layout->addBindAttribLocation("liquidJoins", 14);
        layout->addBindAttribLocation("liquidChannel", 15);
        const auto program = [&](const char* pass) {
            return shaders.getProgram("liquid", { { "liquidPass", pass } }, layout);
        };
        mDropProgram = program(mStats.instanced ? "0" : "3");
        mSheetProgram = program("1");
        mSprayProgram = program("2");
        mWetProgram = program("4");
        mDebugProgram = program("5");

        // Let OSG link the passes while the console is still open. Provide
        // the exact state list so the compile operation never walks the
        // scene or touches frame buffers being filled by the update thread.
        if (auto* ico = scene.getIncrementalCompileOperation(); ico && ico->isActive())
        {
            osgUtil::StateToCompile state(0, nullptr);
            for (auto* p : { mDropProgram.get(), mSheetProgram.get(), mSprayProgram.get(), mWetProgram.get() })
                if (p)
                    state._programs.insert(p);
            state._textures.insert(mMask);
            auto* set = new osgUtil::IncrementalCompileOperation::CompileSet(&parent);
            set->buildCompileMap(ico->getContextSet(), state);
            ico->add(set, false);
        }
    }

    LiquidRenderer::~LiquidRenderer()
    {
        hide();
    }

    void LiquidRenderer::measure(BufferUsage& bytes) const
    {
        for (unsigned i = 0; i < mFrames.size(); ++i)
        {
            const auto& f = mFrames[i];
            if (!f)
                continue;
            const bool live = mVisible && i == mCurrent;
            for (const auto* b : { &f->drops, &f->sheet, &f->spray, &f->wet, f->debug.get() })
                if (b)
                    b->measure(bytes, live);
            for (const auto* attribute : f->filmAttributes())
                bytes.add(live && f->wet.mesh->getNodeMask(), *attribute);
            bytes.add(live && f->drops.mesh->getNodeMask(), *f->impacts);
            bytes.reserved += f->profileData->getTotalSizeInBytes();
            if (live && f->wet.mesh->getNodeMask())
                bytes.active += f->profiles * f->profileData->getRowSizeInBytes();
            bytes.add(false, f->ordered, f->sprayPoints);
        }
    }

    void LiquidRenderer::hide()
    {
        mTimer.drain();
        if (mVisible)
            mParent->removeChild(mFrames[mCurrent]->root);
        mVisible = false;
        mStats = { mStats.instanced };
    }

    void LiquidRenderer::publish(const Simulation& sim, const Projection& projection, const Visibility& view)
    {
        hide();
        if (sim.drops().empty() && sim.beads().empty() && sim.crowns().empty() && sim.fine().empty()
            && sim.mist().empty() && projection.decals().empty() && sim.coatings().empty()
            && !(sim.options.debug == Liquid::Debug::Flow && !sim.patches().empty())
            && !(sim.options.debug == Liquid::Debug::Contacts && !sim.empty() && !sim.traces().empty()))
            return;
        // Update only detached buffers, before cull. There is one read-only
        // snapshot for all cameras and no simulation work in draw traversal.
        mCurrent = (mCurrent + 1) % mFrames.size();
        auto& frame = mFrames[mCurrent];
        if (!frame)
            frame = std::make_unique<Frame>(*this);
        frame->fill(*this, sim, projection, view, mStats);
        if (mStats.batches)
        {
            mParent->addChild(frame->root);
            mVisible = true;
        }
    }
}
