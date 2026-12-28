#ifndef OPENMW_MWRENDER_NPCGUARDIK_H
#define OPENMW_MWRENDER_NPCGUARDIK_H

#include "../mwmechanics/brutalnpccombat.hpp"
#include "griparms.hpp"
#include "vismask.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <osg/BoundingBox>
#include <osg/Camera>
#include <osg/FrameStamp>
#include <osg/Geometry>
#include <osg/NodeVisitor>
#include <osg/Texture>
#include <osg/TriangleIndexFunctor>
#include <string>
#include <utility>
#include <vector>

// Native NPC guard math. The legacy first-person grip solver is not used.
namespace MWRender::NpcGuardIk
{
    // Melee and projectile blocks increment the same counter after contact
    // has been confirmed. A new guard must never replay an earlier impact.
    struct GuardImpact
    {
        static constexpr float sPeak = MWMechanics::BrutalNpcCombat::GuardImpactPeak;
        static constexpr float sEnd = .32f;
        static constexpr std::array<float, 4> sScales{ 1.f, .75f, .5f, .25f };
        // Two directions at two depths for the peak, then at most two
        // depths in the chosen direction for the current frame.
        static constexpr unsigned sMaxSingleFits = 6 * sScales.size();
        // Paired grips also try two axial rolls at each peak.
        static constexpr unsigned sMaxPairedFits = sMaxSingleFits + 8 * sScales.size();
        int blocks = 0;
        float age = sEnd;
        float arc = 0.f;
        float roll = 0.f;
        float limit = 1.f;
        bool giveGround = true;

        float advance(int count, float elapsed)
        {
            // Reverse the return at its current displacement if a second
            // attacker lands a hit. Never snap to rest between impacts.
            if (count > blocks && age > sPeak)
            {
                age = sPeak * ((sEnd - age) / (sEnd - sPeak));
                limit = 1.f;
                if (age <= 1e-4f)
                {
                    arc = 0.f;
                    roll = 0.f;
                    giveGround = true;
                }
            }
            else
                age = std::min(sEnd, age + elapsed);
            if (age >= sEnd)
            {
                arc = 0.f;
                roll = 0.f;
                limit = 1.f;
                giveGround = true;
            }
            blocks = count;
            const float t = age < sPeak ? age / sPeak : (sEnd - age) / (sEnd - sPeak);
            return t * t * (3.f - 2.f * t);
        }

        // Move the struck part of the blade across the attacker's view.
        // A rotation into the depth of the blow alone foreshortens the blade
        // while leaving its projected line (and the contact) almost fixed.
        template <class Fit>
        void deflect(float weight, const osg::Vec3f& contact, const osg::Vec3f& grip, osg::Vec3f shaft,
            osg::Vec3f incoming, const osg::Vec3f& stroke, float degrees, Fit&& fit, float maxRoll = 0.f)
        {
            if (weight <= 0.f || limit == 0.f || shaft.normalize() < .001f || incoming.normalize() < .001f)
                return;
            auto across = incoming ^ shaft;
            if (across.normalize() < .001f)
                return;
            // A blow near the hilt turns the weapon about the grip. Limit
            // lateral travel at distant contacts to about three mesh units.
            const float lever = std::clamp((contact - grip) * shaft, -12.f, 12.f);
            const auto move = [&](float amount, bool retreat) {
                auto pivot = contact - shaft * lever;
                auto turn = osg::Matrixf::rotate(osg::DegreesToRadians(degrees * amount), incoming);
                if (roll != 0.f)
                {
                    // When a low two-handed guard runs out of wrist flexion,
                    // roll the haft about the hands. Both grips stay rigid.
                    pivot = grip;
                    turn.preMultRotate(osg::Quat(osg::DegreesToRadians(roll * std::abs(amount)), shaft));
                }
                const float give = retreat ? std::abs(amount) : 0.f;
                // Striking either end of a staff drives that end away
                // from the attacker. At the grip there is no tilting torque.
                const float tilt = -3.f * give * (lever / 12.f);
                return osg::Matrixf::translate(-pivot) * turn
                    * osg::Matrixf::rotate(osg::DegreesToRadians(tilt), across)
                    * osg::Matrixf::translate(pivot + incoming * (2.5f * give));
            };
            // A zero fraction probes the peak. Positive fractions publish
            // that share of the chosen arc, including any coupled arm motion.
            // Pick one reachable arc for the entire impact. Switching the
            // bend or direction at peak displacement makes the elbow pop.
            if (arc == 0.f)
            {
                const float sign = (across * stroke) * lever >= 0.f ? 1.f : -1.f;
                const auto tryArc = [&](float scale, float twist) {
                    roll = twist;
                    // A low guard can be too close to the abdomen to move
                    // backward. Keep the parry in-plane in that case.
                    for (bool retreat : { true, false })
                    {
                        if (fit(move(sign * scale, retreat), 0.f))
                            arc = sign * scale;
                        else if (fit(move(-sign * scale, retreat), 0.f))
                            arc = -sign * scale;
                        if (arc != 0.f)
                        {
                            giveGround = retreat;
                            return true;
                        }
                    }
                    return false;
                };
                for (float scale : sScales)
                    if (tryArc(scale, 0.f) || (maxRoll > 0.f && (tryArc(scale, maxRoll) || tryArc(scale, -maxRoll))))
                        break;
                if (arc == 0.f)
                    roll = 0.f;
            }
            // A moving shoulder can run out of room partway through the
            // stroke. Shed depth first and keep any smaller range for the
            // rest of this hit, so the blade cannot kick out a second time.
            if (arc != 0.f)
            {
                const float demand = std::clamp(arc * weight, -limit, limit);
                for (float scale : sScales)
                {
                    const float amount = demand * scale;
                    if (!fit(move(amount, giveGround), amount / arc))
                    {
                        if (!giveGround || !fit(move(amount, false), amount / arc))
                            continue;
                        giveGround = false;
                    }
                    if (scale < 1.f)
                        limit = std::abs(amount);
                    return;
                }
            }
            limit = 0.f;
        }
    };

    inline bool finite(const osg::Vec3f& point)
    {
        return std::isfinite(point.x()) && std::isfinite(point.y()) && std::isfinite(point.z());
    }

    inline thread_local bool gPendingTwoHandGuardUrgent = false;

    struct ScopedUrgentGuard
    {
        bool previous;
        explicit ScopedUrgentGuard(bool urgent)
            : previous(gPendingTwoHandGuardUrgent)
        {
            gPendingTwoHandGuardUrgent = urgent;
        }
        ~ScopedUrgentGuard() { gPendingTwoHandGuardUrgent = previous; }
    };

    inline void refreshBoundsAfterPose(osg::Node* root, const osg::NodeVisitor& visitor)
    {
        if (!root)
            return;
        osg::NodeVisitor bounds(osg::NodeVisitor::TRAVERSE_ALL_CHILDREN);
        bounds.setVisitorType(osg::NodeVisitor::UPDATE_VISITOR);
        bounds.setTraversalNumber(visitor.getTraversalNumber());
        if (const auto* stamp = visitor.getFrameStamp())
        {
            thread_local osg::ref_ptr<osg::FrameStamp> reusableStamp;
            if (!reusableStamp || reusableStamp->referenceCount() > 1)
                reusableStamp = new osg::FrameStamp(*stamp);
            else
                *reusableStamp = *stamp;
            bounds.setFrameStamp(reusableStamp.get());
        }
        bounds.setNodeMaskOverride(~0u);
        root->accept(bounds);
    }

    template <class PreparedMesh>
    inline bool buildPreparedGuardMesh(PreparedMesh& out,
        const std::vector<std::array<osg::Vec3f, 3>>& localTriangles, const osg::Matrixf& itemWorld, float padding)
    {
        out.triangles.reserve(localTriangles.size());
        const osg::Vec3f pad(padding, padding, padding);
        for (std::size_t i = 0; i < localTriangles.size(); ++i)
        {
            const auto& local = localTriangles[i];
            typename PreparedMesh::Tri tri;
            tri.face = i;
            for (unsigned k = 0; k < 3; ++k)
                tri.v[k] = local[k] * itemWorld;
            if (!finite(tri.v[0]) || !finite(tri.v[1]) || !finite(tri.v[2])
                || ((tri.v[1] - tri.v[0]) ^ (tri.v[2] - tri.v[0])).length2() < 1e-12f)
                continue;
            tri.box.expandBy(tri.v[0]);
            tri.box.expandBy(tri.v[1]);
            tri.box.expandBy(tri.v[2]);
            out.bounds.expandBy(tri.box);
            tri.box._min -= pad;
            tri.box._max += pad;
            out.triangles.push_back(tri);
        }
        if (!out.bounds.valid())
            return false;
        out.bounds._min -= pad;
        out.bounds._max += pad;
        return !out.triangles.empty();
    }

    inline std::optional<osg::Matrixd> nodeWorldD(const osg::Node* node, bool skipSelf = false)
    {
        if (!node)
            return {};
        const auto fallback = [&]() -> std::optional<osg::Matrixd> {
            const auto paths = const_cast<osg::Node*>(node)->getParentalNodePaths();
            if (paths.empty())
                return {};
            auto path = paths.front();
            if (skipSelf && !path.empty())
                path.pop_back();
            return osg::computeLocalToWorld(path);
        };
        const osg::Node* cur = node;
        if (skipSelf)
        {
            const unsigned parents = node->getNumParents();
            if (parents == 0)
                return osg::Matrixd();
            if (parents > 1)
                return fallback();
            cur = node->getParent(0);
        }
        std::array<const osg::Node*, 64> stack;
        std::size_t depth = 0;
        while (cur)
        {
            if (const osg::Camera* camera = cur->asCamera())
            {
                if (camera->getReferenceFrame() != osg::Transform::RELATIVE_RF || camera->getNumParents() == 0)
                    break;
            }
            if (depth >= stack.size())
                return fallback();
            stack[depth++] = cur;
            const unsigned parents = cur->getNumParents();
            if (parents == 0)
                break;
            if (parents > 1)
                return fallback();
            cur = cur->getParent(0);
        }
        osg::Matrixd matrix;
        for (std::size_t i = depth; i > 0; --i)
            if (const auto* transform = stack[i - 1]->asTransform())
                transform->computeLocalToWorldMatrix(matrix, nullptr);
        return matrix;
    }

    inline std::optional<osg::Matrixf> nodeWorld(const osg::Node* node)
    {
        const auto world = nodeWorldD(node);
        if (!world)
            return {};
        return osg::Matrixf(*world);
    }

    inline osg::Matrixd metricToWorldD(const GripArm& arm)
    {
        if (arm.bones[0])
            if (const auto parent = nodeWorldD(arm.bones[0], /*skipSelf=*/true))
                return *parent;
        return osg::Matrixd(arm.parent);
    }

    struct MeshTriangles
    {
        std::vector<std::array<unsigned int, 3>> values;
        void operator()(unsigned int a, unsigned int b, unsigned int c) { values.push_back({ a, b, c }); }
    };

    // A metal head and a wooden haft can belong to the same weapon.
    // Store one diffuse texture per drawable, never one string per face.
    struct GuardSurfaces
    {
        std::vector<std::pair<std::size_t, std::string>> ranges;

        std::string texture(std::size_t triangle) const
        {
            for (const auto& [end, name] : ranges)
                if (triangle < end)
                    return name;
            return {};
        }
    };

    // Guard contact comes from the actual equipped item's material. Cache it
    // in item space; only its rigid bone attachment changes between frames.
    class GuardMeshVisitor : public osg::NodeVisitor
    {
        osg::Matrixf mRootInverse;

    public:
        std::vector<std::array<osg::Vec3f, 3>> triangles;
        osg::BoundingBox bounds;
        GuardSurfaces surfaces;

        explicit GuardMeshVisitor(osg::Node* root)
            : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
            , mRootInverse(osg::Matrixf::inverse(osg::computeLocalToWorld(osg::NodePath{ root })))
        {
            setTraversalMask(~(Mask_UpdateVisitor | Mask_Effect | Mask_ParticleSystem));
        }

        void apply(osg::Geometry& geometry) override
        {
            const auto* vertices = dynamic_cast<const osg::Vec3Array*>(geometry.getVertexArray());
            if (!vertices)
                return;
            const auto start = triangles.size();
            const osg::Matrixf local = osg::computeLocalToWorld(getNodePath()) * mRootInverse;
            osg::TriangleIndexFunctor<MeshTriangles> faces;
            geometry.accept(faces);
            for (const auto& face : faces.values)
            {
                if (face[0] >= vertices->size() || face[1] >= vertices->size() || face[2] >= vertices->size())
                    continue;
                std::array<osg::Vec3f, 3> triangle;
                for (unsigned i = 0; i < 3; ++i)
                    triangle[i] = (*vertices)[face[i]] * local;
                if (!finite(triangle[0]) || !finite(triangle[1]) || !finite(triangle[2])
                    || ((triangle[1] - triangle[0]) ^ (triangle[2] - triangle[0])).length2() < 1e-8f)
                    continue;
                triangles.push_back(triangle);
                for (const auto& point : triangle)
                    bounds.expandBy(point);
            }
            if (triangles.size() == start)
                return;
            std::string name;
            const auto& path = getNodePath();
            for (auto node = path.rbegin(); node != path.rend() && name.empty(); ++node)
            {
                const auto* state = (*node)->getStateSet();
                if (!state)
                    continue;
                for (unsigned unit = 0; unit < state->getTextureAttributeList().size(); ++unit)
                {
                    const auto* texture = dynamic_cast<const osg::Texture*>(
                        state->getTextureAttribute(unit, osg::StateAttribute::TEXTURE));
                    if (texture && (unit == 0 || texture->getName() == "diffuseMap")
                        && texture->getNumImages() && texture->getImage(0))
                    {
                        name = texture->getImage(0)->getFileName();
                        break;
                    }
                }
            }
            surfaces.ranges.emplace_back(triangles.size(), std::move(name));
        }
    };

    inline osg::Vec3f closestPoint(const osg::Vec3f& point, const std::array<osg::Vec3f, 3>& triangle)
    {
        const auto& a = triangle[0];
        const auto& b = triangle[1];
        const auto& c = triangle[2];
        const osg::Vec3f ab = b - a, ac = c - a, ap = point - a;
        if ((ab ^ ac).length2() < 1e-20f)
        {
            // Degenerate triangles are segments or points. Handle them before
            // the barycentric edge tests, which can also divide by zero.
            const auto onSegment = [&](const osg::Vec3f& start, const osg::Vec3f& end) {
                const osg::Vec3f edge = end - start;
                const float length2 = edge.length2();
                return length2 > 0.f ? start + edge * std::clamp((point - start) * edge / length2, 0.f, 1.f) : start;
            };
            osg::Vec3f closest = onSegment(a, b);
            for (const auto candidate : { onSegment(a, c), onSegment(b, c) })
                if ((point - candidate).length2() < (point - closest).length2())
                    closest = candidate;
            return closest;
        }
        const float d1 = ab * ap, d2 = ac * ap;
        if (d1 <= 0.f && d2 <= 0.f)
            return a;
        const osg::Vec3f bp = point - b;
        const float d3 = ab * bp, d4 = ac * bp;
        if (d3 >= 0.f && d4 <= d3)
            return b;
        const float vc = d1 * d4 - d3 * d2;
        if (vc <= 0.f && d1 >= 0.f && d3 <= 0.f)
            return a + ab * (d1 / (d1 - d3));
        const osg::Vec3f cp = point - c;
        const float d5 = ab * cp, d6 = ac * cp;
        if (d6 >= 0.f && d5 <= d6)
            return c;
        const float vb = d5 * d2 - d1 * d6;
        if (vb <= 0.f && d2 >= 0.f && d6 <= 0.f)
            return a + ac * (d2 / (d2 - d6));
        const float va = d3 * d6 - d5 * d4;
        if (va <= 0.f && d4 - d3 >= 0.f && d5 - d6 >= 0.f)
            return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
        const float sum = va + vb + vc;
        if (std::abs(sum) < 1e-20f)
            return a;
        const float inverse = 1.f / sum;
        return a + ab * (vb * inverse) + ac * (vc * inverse);
    }

    inline std::optional<float> segmentTriangleHit(
        const osg::Vec3f& origin, const osg::Vec3f& end, const std::array<osg::Vec3f, 3>& triangle)
    {
        const osg::Vec3d direction = osg::Vec3d(end) - osg::Vec3d(origin);
        const osg::Vec3d first = osg::Vec3d(triangle[1]) - osg::Vec3d(triangle[0]);
        const osg::Vec3d second = osg::Vec3d(triangle[2]) - osg::Vec3d(triangle[0]);
        const auto cross = direction ^ second;
        const double determinant = first * cross;
        if (std::abs(determinant) < 1e-10)
            return {};
        const osg::Vec3d offset = osg::Vec3d(origin) - osg::Vec3d(triangle[0]);
        const double u = (offset * cross) / determinant;
        const auto other = offset ^ first;
        const double v = (direction * other) / determinant;
        const double time = (second * other) / determinant;
        constexpr double epsilon = 1e-8;
        if (u < -epsilon || v < -epsilon || u + v > 1.0 + epsilon || time < -epsilon || time > 1.0 + epsilon)
            return {};
        return std::clamp(float(time), 0.f, 1.f);
    }

    struct SegmentMeshGap
    {
        double squared = std::numeric_limits<double>::infinity();
        osg::Vec3f point;
    };

    inline SegmentMeshGap segmentEdgeGap(
        const osg::Vec3f& origin, const osg::Vec3f& end, const osg::Vec3f& first, const osg::Vec3f& second)
    {
        const osg::Vec3d along = osg::Vec3d(end) - osg::Vec3d(origin);
        const osg::Vec3d edge = osg::Vec3d(second) - osg::Vec3d(first);
        const osg::Vec3d offset = osg::Vec3d(origin) - osg::Vec3d(first);
        const double a = along * along, e = edge * edge, f = edge * offset;
        double s = 0.0, t = 0.0;
        constexpr double epsilon = 1e-12;
        if (a <= epsilon)
            t = e > epsilon ? std::clamp(f / e, 0.0, 1.0) : 0.0;
        else
        {
            const double c = along * offset;
            if (e <= epsilon)
                s = std::clamp(-c / a, 0.0, 1.0);
            else
            {
                const double b = along * edge, denominator = a * e - b * b;
                if (denominator > epsilon)
                    s = std::clamp((b * f - c * e) / denominator, 0.0, 1.0);
                t = (b * s + f) / e;
                if (t < 0.0)
                {
                    t = 0.0;
                    s = std::clamp(-c / a, 0.0, 1.0);
                }
                else if (t > 1.0)
                {
                    t = 1.0;
                    s = std::clamp((b - c) / a, 0.0, 1.0);
                }
            }
        }
        const osg::Vec3d meshPoint = osg::Vec3d(first) + edge * t;
        return { (osg::Vec3d(origin) + along * s - meshPoint).length2(), osg::Vec3f(meshPoint) };
    }

    struct GuardMeshHit
    {
        std::size_t face;
        bool hit;
        float gap;
        osg::Vec3f point;
    };

    inline std::optional<GuardMeshHit> traceGuardTriangles(const osg::Vec3f& origin, const osg::Vec3f& end,
        const osg::Matrixf& itemWorld, const std::vector<std::array<osg::Vec3f, 3>>& triangles)
    {
        SegmentMeshGap nearest;
        float firstHit = std::numeric_limits<float>::infinity();
        std::size_t face = 0;
        for (std::size_t index = 0; index < triangles.size(); ++index)
        {
            const auto& local = triangles[index];
            std::array<osg::Vec3f, 3> triangle;
            for (unsigned point = 0; point < 3; ++point)
                triangle[point] = local[point] * itemWorld;
            if (!finite(triangle[0]) || !finite(triangle[1]) || !finite(triangle[2])
                || ((triangle[1] - triangle[0]) ^ (triangle[2] - triangle[0])).length2() < 1e-12f)
                continue;
            if (const auto hit = segmentTriangleHit(origin, end, triangle); hit && *hit < firstHit)
            {
                firstHit = *hit;
                face = index;
            }
            if (std::isfinite(firstHit))
                continue;
            const auto before = nearest.squared;
            for (const auto& endpoint : { origin, end })
            {
                const auto meshPoint = closestPoint(endpoint, triangle);
                const double squared = (osg::Vec3d(endpoint) - osg::Vec3d(meshPoint)).length2();
                if (squared < nearest.squared)
                    nearest = { squared, meshPoint };
            }
            for (unsigned edge = 0; edge < 3; ++edge)
            {
                const auto gap = segmentEdgeGap(origin, end, triangle[edge], triangle[(edge + 1) % 3]);
                if (gap.squared < nearest.squared)
                    nearest = gap;
            }
            if (nearest.squared < before)
                face = index;
        }
        if (std::isfinite(firstHit))
            return GuardMeshHit{ face, true, 0.f, origin + (end - origin) * firstHit };
        if (std::isfinite(nearest.squared))
            return GuardMeshHit{ face, false, float(std::sqrt(nearest.squared)), nearest.point };
        return {};
    }

    inline float matrixError(const osg::Matrixf& a, const osg::Matrixf& b)
    {
        float result = 0.f;
        for (unsigned i = 0; i < 16; ++i)
            result = std::max(result, std::abs(a.ptr()[i] - b.ptr()[i]));
        return result;
    }

    inline float orthogonalityError(const osg::Matrixf& matrix)
    {
        float result = 0.f;
        for (unsigned row = 0; row < 3; ++row)
            for (unsigned other = 0; other < 3; ++other)
            {
                float product = 0.f;
                for (unsigned column = 0; column < 3; ++column)
                    product += matrix(row, column) * matrix(other, column);
                result = std::max(result, std::abs(product - (row == other ? 1.f : 0.f)));
            }
        return result;
    }

    inline bool captureGuardArm(const Animation::NodeMap& nodes, bool left, GripArm& arm)
    {
        const std::string prefix = left ? "Bip01 L " : "Bip01 R ";
        unsigned joint = 0;
        for (const char* suffix : { "UpperArm", "Forearm", "Hand" })
        {
            const auto found = nodes.find(prefix + suffix);
            if (found == nodes.end())
                return false;
            auto* bone = found->second.get();
            if (joint && (!bone->getNumParents() || bone->getParent(0) != arm.bones[joint - 1]))
                return false;
            arm.bones[joint] = bone;
            arm.source[joint] = bone->getMatrix();
            if (!joint)
            {
                const auto parent = nodeWorldD(bone, /*skipSelf=*/true);
                if (!parent)
                    return false;
                arm.parent = osg::Matrixf(*parent);
            }
            arm.world[joint] = arm.source[joint] * (joint ? arm.world[joint - 1] : arm.parent);
            ++joint;
        }
        return true;
    }

    inline std::optional<osg::Vec3f> materialWitness(const std::vector<std::array<osg::Vec3f, 3>>& triangles,
        const osg::Vec3f& desired, const osg::Vec3f& axis, float minimum, float maximum)
    {
        float best = std::numeric_limits<float>::max();
        std::optional<osg::Vec3f> result;
        for (const auto& triangle : triangles)
        {
            const auto candidate = closestPoint(desired, triangle);
            const float coordinate = candidate * axis;
            if (coordinate < minimum || coordinate > maximum)
                continue;
            const float score = (candidate - desired).length2();
            if (score < best)
            {
                best = score;
                result = candidate;
            }
        }
        return result;
    }

    inline osg::Matrixf rotationOnly(const osg::Matrixf& matrix)
    {
        osg::Vec3f translation, scale;
        osg::Quat rotation, scaleOrientation;
        matrix.decompose(translation, rotation, scale, scaleOrientation);
        return osg::Matrixf::rotate(rotation);
    }

    inline float rotationDistanceDegrees(const osg::Quat& first, const osg::Quat& second)
    {
        const double dot
            = first.x() * second.x() + first.y() * second.y() + first.z() * second.z() + first.w() * second.w();
        const double firstNorm = first.length2(), secondNorm = second.length2();
        if (!std::isfinite(dot) || !std::isfinite(firstNorm) || !std::isfinite(secondNorm) || firstNorm <= 1e-20
            || secondNorm <= 1e-20)
            return std::numeric_limits<float>::infinity();
        const double normalized = dot / std::sqrt(firstNorm * secondNorm);
        return float(osg::RadiansToDegrees(2.0 * std::acos(std::clamp(std::abs(normalized), 0.0, 1.0))));
    }

    struct JointAngles
    {
        float swing = 0.f, twist = 0.f;
    };

    inline JointAngles jointAngles(
        const osg::Matrixf& authoredRotation, const osg::Matrixf& local, const osg::Vec3f& axis)
    {
        const osg::Quat delta
            = (osg::Matrixf::inverse(authoredRotation) * osg::Matrixf::rotate(local.getRotate())).getRotate();
        const float projection = delta.x() * axis.x() + delta.y() * axis.y() + delta.z() * axis.z();
        const float length = std::sqrt(projection * projection + delta.w() * delta.w());
        if (length < 1e-6f)
            return { 180.f, 0.f };
        const osg::Quat twist(axis.x() * projection / length, axis.y() * projection / length,
            axis.z() * projection / length, delta.w() / length);
        const osg::Quat swing = delta * twist.inverse();
        const float angle = 2.f * std::atan2(projection, float(delta.w()));
        return { osg::RadiansToDegrees(2.f * std::acos(std::clamp(float(std::abs(swing.w())), 0.f, 1.f))),
            osg::RadiansToDegrees(std::atan2(std::sin(angle), std::cos(angle))) };
    }

    struct GuardJointMetrics
    {
        float wristSwing = 0.f, wristTwist = 0.f, palmFlex = 0.f, palmSide = 0.f;
        float foreTwist = 0.f, upperSwing = 0.f, upperTwist = 0.f, reach = 0.f, inward = 0.f;
        float signedElbowFlex = 0.f, elbowHingeError = 0.f;
        float clearance = std::numeric_limits<float>::infinity(), elbowFlex = 0.f;
        float stanceMargin = std::numeric_limits<float>::infinity();
        float shieldHeight = 0.f, shieldForward = 0.f, shieldTilt = 0.f;
        osg::Vec3f shieldCenter;
        osg::Vec3f palmForward, palmLateral, palmNormal;

        bool natural() const
        {
            return wristSwing <= 40.f && std::abs(wristTwist) <= 45.f && std::abs(palmFlex) <= 60.f
                && std::abs(palmSide) <= 35.f && std::abs(foreTwist) <= 40.f && std::abs(foreTwist + wristTwist) <= 85.f
                && upperSwing <= 110.f && std::abs(upperTwist) <= 70.f && signedElbowFlex >= -.1f
                && signedElbowFlex <= 145.1f && elbowHingeError <= 5.f && inward <= 0.f && clearance >= 0.f
                && elbowFlex <= 145.1f;
        }

        bool working() const { return natural() && stanceMargin >= 0.f; }

        std::array<float, 14> hardViolations() const
        {
            const auto excess = [](float value, float limit) { return std::max(std::abs(value) - limit, 0.f); };
            return { excess(wristSwing, 40.f), excess(wristTwist, 45.f), excess(palmFlex, 60.f), excess(palmSide, 35.f),
                excess(foreTwist, 40.f), excess(foreTwist + wristTwist, 85.f), excess(upperSwing, 110.f),
                excess(upperTwist, 70.f), std::max(-signedElbowFlex, 0.f), std::max(signedElbowFlex - 145.1f, 0.f),
                excess(elbowHingeError, 5.f), inward * 4.f, std::max(-clearance, 0.f) * 10.f,
                excess(elbowFlex, 145.1f) };
        }

        bool improves(const GuardJointMetrics& previous) const
        {
            const auto before = previous.hardViolations(), after = hardViolations();
            float improvement = 0.f;
            for (unsigned bound = 0; bound < before.size(); ++bound)
            {
                if (after[bound] > before[bound] + .0001f)
                    return false;
                improvement += before[bound] - after[bound];
            }
            return improvement > .0001f;
        }

        float score() const
        {
            const auto excess = [](float value, float limit) { return std::max(std::abs(value) - limit, 0.f); };
            const float violation = excess(wristSwing, 40.f) + excess(wristTwist, 45.f) + excess(palmFlex, 60.f)
                + excess(palmSide, 35.f) + excess(foreTwist, 40.f) + excess(foreTwist + wristTwist, 85.f)
                + excess(upperSwing, 110.f) + excess(upperTwist, 70.f) + excess(elbowHingeError, 5.f)
                + std::max(-signedElbowFlex, 0.f) + inward * 4.f + std::max(-clearance, 0.f) * 10.f
                + std::max(-stanceMargin, 0.f) * 10.f;
            return (working() ? 0.f : 1e6f + violation * 1000.f) + reach * 100.f + wristSwing * wristSwing * .002f
                + wristTwist * wristTwist * .001f + excess(palmSide, 25.f) * .08f + std::abs(foreTwist) * .01f
                + upperSwing * .01f;
        }
    };

    struct GuardJointSource
    {
        GripArm arm;
        osg::Matrixf parentInverse, handRotation, upperRotation, foreZeroRotation;
        osg::Matrixf metricToWorld, metricToActor, itemToHand;
        osg::Vec3f wristAxis, upperAxis, upperHingeLocal, foreHingeLocal;
        osg::Vec3f palmForward, palmLateral, outward;
        float upperLength = 0.f, foreLength = 0.f;
        struct Capsule
        {
            osg::Vec3f from, to;
            float radius;
        };
        std::vector<Capsule> body;
        std::vector<osg::Vec3f> itemPoints;
        bool shield = false;
        osg::Vec3f itemCenter, torsoActor, pelvisActor, forwardActor;
        std::array<osg::Vec3f, 2> shieldTangents;
        float shieldNormalSign = 1.f, minimumShieldHeight = 0.f;

        osg::Matrixf foreLocal(float flex, float pronation) const
        {
            auto result = foreZeroRotation * osg::Matrixf::rotate(flex, upperHingeLocal);
            if (pronation != 0.f)
            {
                auto direction = osg::Matrixf::transform3x3(osg::Vec3f(arm.source[2].getTrans()), result);
                if (direction.normalize() >= 1e-5f)
                    result = result * osg::Matrixf::rotate(pronation, direction);
            }
            result.setTrans(arm.source[1].getTrans());
            return result;
        }

        GuardJointMetrics measure(
            const std::array<osg::Matrixf, 3>& local, const std::array<osg::Matrixf, 3>& world, float reach) const
        {
            auto result = measureWrist(local[2], jointAngles(upperRotation, local[0], upperAxis).twist);
            finishMeasure(result, world, reach);
            return result;
        }

        GuardJointMetrics measureWrist(const osg::Matrixf& hand, float upperTwist) const
        {
            GuardJointMetrics result;
            const auto wrist = jointAngles(handRotation, hand, wristAxis);
            result.wristSwing = wrist.swing;
            result.wristTwist = wrist.twist;
            result.upperTwist = upperTwist;
            return result;
        }

        void finishMeasure(GuardJointMetrics& result, const std::array<osg::Matrixf, 3>& world, float reach) const
        {
            osg::Vec3f upper = world[1].getTrans() - world[0].getTrans();
            if (upper.normalize() < 1e-5f)
                upper = upperAxis;
            result.upperSwing = osg::RadiansToDegrees(std::acos(std::clamp(upper * upperAxis, -1.f, 1.f)));
            result.inward
                = std::max(-osg::Vec3f(world[1].getTrans() - world[0].getTrans()) * outward - upperLength * .25f, 0.f);
            const auto handWorld = world[2] * metricToWorld;
            result.palmForward = osg::Matrixf::transform3x3(palmForward, handWorld);
            if (result.palmForward.normalize() < 1e-5f)
                result.palmForward = osg::Vec3f(1.f, 0.f, 0.f);
            result.palmLateral = osg::Matrixf::transform3x3(palmLateral, handWorld);
            result.palmLateral -= result.palmForward * (result.palmLateral * result.palmForward);
            if (result.palmLateral.normalize() < 1e-5f)
            {
                const osg::Vec3f fallback = std::abs(result.palmForward.z()) < .9f ? osg::Vec3f(0.f, 0.f, 1.f)
                                                                                    : osg::Vec3f(1.f, 0.f, 0.f);
                result.palmLateral = result.palmForward ^ fallback;
                result.palmLateral.normalize();
            }
            result.palmNormal = result.palmForward ^ result.palmLateral;
            osg::Vec3f fore = (world[2].getTrans() * metricToWorld) - (world[1].getTrans() * metricToWorld);
            if (fore.normalize() < 1e-5f)
                fore = result.palmForward;
            result.palmFlex = osg::RadiansToDegrees(std::atan2(fore * result.palmNormal, fore * result.palmForward));
            result.palmSide = osg::RadiansToDegrees(std::atan2(fore * result.palmLateral, fore * result.palmForward));
            result.reach = reach;
            osg::Vec3f metricFore = world[2].getTrans() - world[1].getTrans();
            if (metricFore.normalize() < 1e-5f)
                metricFore = upper;
            result.elbowFlex = osg::RadiansToDegrees(std::acos(std::clamp(upper * metricFore, -1.f, 1.f)));
            auto hinge = osg::Matrixf::transform3x3(upperHingeLocal, world[0]);
            if (hinge.normalize() < 1e-5f)
                hinge = osg::Vec3f(0.f, 0.f, 1.f);
            const auto bend = upper ^ metricFore;
            result.signedElbowFlex = osg::RadiansToDegrees(std::atan2(hinge * bend, upper * metricFore));
            if (bend.length2() > .0001f)
                result.elbowHingeError
                    = osg::RadiansToDegrees(std::acos(std::clamp(hinge * (bend / bend.length()), -1.f, 1.f)));
            auto forePlane = osg::Matrixf::transform3x3(foreHingeLocal, world[1]);
            forePlane -= metricFore * (forePlane * metricFore);
            if (forePlane.normalize() < 1e-5f)
                forePlane = hinge;
            result.foreTwist = osg::RadiansToDegrees(std::atan2(metricFore * (hinge ^ forePlane), hinge * forePlane));
            const auto clearance = [&](const osg::Vec3f& point, float padding) {
                float best = std::numeric_limits<float>::infinity();
                for (const auto& capsule : body)
                {
                    const auto axis = capsule.to - capsule.from;
                    const float parameter
                        = std::clamp((point - capsule.from) * axis / std::max(axis.length2(), .001f), 0.f, 1.f);
                    best
                        = std::min(best, (point - capsule.from - axis * parameter).length() - capsule.radius - padding);
                }
                return best;
            };
            result.clearance = std::min(clearance(world[1].getTrans() * metricToActor, 1.5f),
                clearance(world[2].getTrans() * metricToActor, 2.f));
            const auto item = itemToHand * world[2] * metricToActor;
            for (const auto& point : itemPoints)
                result.clearance = std::min(result.clearance, clearance(point * item, 1.f));
            if (shield)
            {
                result.shieldCenter = itemCenter * item;
                auto normal = (osg::Matrixf::transform3x3(shieldTangents[0], item)
                                  ^ osg::Matrixf::transform3x3(shieldTangents[1], item))
                    * shieldNormalSign;
                normal.normalize();
                result.shieldHeight = result.shieldCenter.z() - pelvisActor.z();
                result.shieldForward = (result.shieldCenter - torsoActor) * forwardActor;
                result.shieldTilt = osg::RadiansToDegrees(std::asin(std::clamp(std::abs(normal.z()), 0.f, 1.f)));
                result.stanceMargin = std::min({ result.shieldCenter.z() - minimumShieldHeight,
                    result.shieldForward - 18.f, (25.f - result.shieldTilt) * .25f });
            }
        }
    };

    struct GuardJointPose
    {
        std::array<osg::Matrixf, 3> local, world;
        GuardJointMetrics metrics;
    };

    // A hand target and elbow swivel fix the upper arm. Only the forearm
    // and wrist change while sharing twist or retrying at a joint limit.
    struct GuardJointFit
    {
        const GuardJointSource& source;
        osg::Vec3d target;
        osg::Vec3f elbow, foreAxis;
        osg::Matrixf hand, fore, upperInverse, upperLocal, upperWorld;
        float upperTwist;

        bool evaluate(GuardJointPose& candidate, const osg::Matrixf& foreWorld, float limit) const
        {
            auto& local = candidate.local;
            local[2] = osg::Matrixf::rotate((hand * osg::Matrixf::inverse(foreWorld)).getRotate());
            local[2].setTrans(source.arm.source[2].getTrans());
            candidate.metrics = source.measureWrist(local[2], upperTwist);
            // All remaining penalties are non-negative. Only prune an already
            // invalid wrist or shoulder, since a natural pose wins regardless of cost.
            if (std::isfinite(limit) && !candidate.metrics.natural() && candidate.metrics.score() > limit)
                return false;
            local[0] = upperLocal;
            local[1] = osg::Matrixf::rotate((foreWorld * upperInverse).getRotate());
            local[1].setTrans(source.arm.source[1].getTrans());
            candidate.world[0] = upperWorld;
            candidate.world[1] = local[1] * upperWorld;
            candidate.world[2] = local[2] * candidate.world[1];
            source.finishMeasure(candidate.metrics, candidate.world, (target - candidate.world[2].getTrans()).length());
            return true;
        }

        osg::Matrixf rotatedFore(float pronationDegrees) const
        {
            return fore * osg::Matrixf::translate(-elbow)
                * osg::Matrixf::rotate(osg::DegreesToRadians(pronationDegrees), foreAxis)
                * osg::Matrixf::translate(elbow);
        }

        GuardJointPose solve(float pronationDegrees) const
        {
            GuardJointPose result;
            evaluate(result, rotatedFore(pronationDegrees), std::numeric_limits<float>::infinity());
            return result;
        }

        bool trySolve(GuardJointPose& result, float limit) const
        {
            // The upper arm is fixed across all three pronation trials.
            if (std::isfinite(limit))
            {
                GuardJointMetrics shoulder;
                shoulder.upperTwist = upperTwist;
                if (!shoulder.natural() && shoulder.score() > limit)
                    return false;
            }
            bool selected = evaluate(result, fore, limit);
            // Even a rejected neutral wrist determines both pronation trials.
            const float twist = std::abs(result.metrics.wristTwist);
            if (twist > 20.f)
            {
                const float amount = std::min(twist, 40.f);
                float best = selected ? result.metrics.score() : std::numeric_limits<float>::infinity();
                for (float sign : { -1.f, 1.f })
                {
                    GuardJointPose candidate;
                    if (!evaluate(candidate, rotatedFore(amount * sign), std::min(limit, best)))
                        continue;
                    const float score = candidate.metrics.score();
                    if (!selected || score < best)
                    {
                        result = candidate;
                        best = score;
                        selected = true;
                    }
                }
            }
            return selected;
        }

        GuardJointPose solve() const
        {
            GuardJointPose result;
            trySolve(result, std::numeric_limits<float>::infinity());
            return result;
        }
    };

    inline GuardJointFit prepareGuardJoint(
        const GuardJointSource& source, const osg::Matrixf& requestedHand, float swivelDegrees)
    {
        auto hand = requestedHand;
        const osg::Vec3f shoulder = source.arm.world[0].getTrans();
        osg::Vec3f axis = hand.getTrans() - shoulder;
        const float distance = axis.normalize();
        if (distance < .001f)
            axis = osg::Vec3f(0, 0, -1);
        const float minimum = std::sqrt(std::max(0.f,
            source.upperLength * source.upperLength + source.foreLength * source.foreLength
                + 2.f * source.upperLength * source.foreLength * std::cos(osg::DegreesToRadians(145.f))));
        const float maxReach = std::max(1e-4f, source.upperLength + source.foreLength - .01f);
        const float minReach = std::min(minimum, maxReach);
        const float reach = std::max(1e-4f, std::clamp(distance, minReach, maxReach));
        const auto wrist = shoulder + axis * reach;
        hand.setTrans(wrist);
        const float along
            = (source.upperLength * source.upperLength - source.foreLength * source.foreLength + reach * reach)
            / (2.f * reach);
        const float radius = std::sqrt(std::max(source.upperLength * source.upperLength - along * along, 0.f));
        const auto center = shoulder + axis * along;
        auto neutralUpper = source.upperRotation;
        neutralUpper.setTrans(shoulder);
        const osg::Vec3f neutralElbow = source.arm.source[1].getTrans() * neutralUpper;
        osg::Vec3f pole = neutralElbow - center;
        pole -= axis * (pole * axis);
        if (pole.normalize() < .001f)
        {
            pole = source.arm.world[1].getTrans() - center;
            pole -= axis * (pole * axis);
            if (pole.normalize() < .001f)
            {
                pole = source.outward - axis * (source.outward * axis);
                if (pole.normalize() < .001f)
                {
                    const osg::Vec3f fallback = std::abs(axis.z()) < .9f ? osg::Vec3f(0.f, 0.f, 1.f)
                                                                         : osg::Vec3f(1.f, 0.f, 0.f);
                    pole = axis ^ fallback;
                    pole.normalize();
                }
            }
        }
        const auto elbow = center + osg::Quat(osg::DegreesToRadians(swivelDegrees), axis) * pole * radius;
        osg::Quat upperSwing;
        const osg::Vec3f sourceUpperDirection = neutralElbow - shoulder;
        const osg::Vec3f desiredUpperDirection = elbow - shoulder;
        const osg::Vec3f desiredForeDirection = wrist - elbow;
        upperSwing.makeRotate(sourceUpperDirection, desiredUpperDirection);
        auto desiredUpper = desiredUpperDirection;
        desiredUpper.normalize();
        auto desiredFore = desiredForeDirection;
        desiredFore.normalize();
        auto desiredHinge = desiredUpper ^ desiredFore;
        if (desiredHinge.normalize() < .001f)
            desiredHinge = osg::Matrixf::transform3x3(source.upperHingeLocal, neutralUpper);
        auto movedHinge
            = osg::Matrixf::transform3x3(source.upperHingeLocal, neutralUpper * osg::Matrixf::rotate(upperSwing));
        movedHinge.normalize();
        const float upperRoll = std::atan2(desiredUpper * (movedHinge ^ desiredHinge), movedHinge * desiredHinge);
        const auto turn = osg::Matrixf::rotate(upperSwing) * osg::Matrixf::rotate(upperRoll, desiredUpper);
        const auto upper = neutralUpper * osg::Matrixf::translate(-shoulder) * turn * osg::Matrixf::translate(shoulder);
        const float flex = std::atan2(desiredHinge * (desiredUpper ^ desiredFore), desiredUpper * desiredFore);
        const auto fore = source.foreLocal(flex, 0.f) * upper;
        auto upperLocal = osg::Matrixf::rotate((upper * source.parentInverse).getRotate());
        upperLocal.setTrans(source.arm.source[0].getTrans());
        return { source, requestedHand.getTrans(), elbow, desiredFore, hand, fore, osg::Matrixf::inverse(upper),
            upperLocal, upperLocal * source.arm.parent,
            jointAngles(source.upperRotation, upperLocal, source.upperAxis).twist };
    }

    inline GuardJointPose solveGuardJoint(const GuardJointSource& source, const osg::Matrixf& requestedHand,
        float swivelDegrees, std::optional<float> pronationDegrees = {})
    {
        const auto fit = prepareGuardJoint(source, requestedHand, swivelDegrees);
        return pronationDegrees ? fit.solve(*pronationDegrees) : fit.solve();
    }
}

#endif
