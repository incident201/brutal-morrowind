#include "npcanimation.hpp"

#include <osg/FrameStamp>

#include <cmath>

#include <components/misc/strings/algorithm.hpp>
#include <components/sceneutil/skeleton.hpp>

#include "../mwphysics/physicssystem.hpp"
#include "../mwphysics/gripsurface.hpp"

#include "griparms.hpp"

namespace MWRender
{
    namespace
    {
        struct Palm
        {
            osg::Vec3f center;
            osg::Vec3f forward;
            osg::Vec3f normal;
            float width;
        };

        Palm palmGeometry(const Animation::NodeMap& nodes, const char* prefix, bool shaft, bool fist)
        {
            const auto finger = [&](int i) {
                const auto it = nodes.find(std::string(prefix) + std::to_string(i));
                return it == nodes.end() ? osg::Vec3f() : osg::Vec3f(it->second->getMatrix().getTrans());
            };
            const osg::Vec3f knuckles = (finger(1) + finger(2) + finger(3) + finger(4)) * .25f;
            osg::Vec3f forward = knuckles;
            if (forward.normalize() < .001f)
                forward.set(1, 0, 0);
            osg::Vec3f normal(0, 1, 0);
            normal -= forward * (normal * forward);
            normal.normalize();
            // Rest a broad object in the palm. A narrow handle crosses the
            // base of the fingers so the fingers can close over its far side.
            return { knuckles * (fist ? .88f : shaft ? 1.09f : .80f)
                    + normal * (fist ? .70f : shaft ? .85f : .55f), forward, normal,
                std::max(2.f, (finger(4) - finger(1)).length()) };
        }

        osg::Vec3f direction(const osg::Vec3f& axis, const osg::Matrixf& matrix)
        {
            auto result = osg::Matrixf::transform3x3(axis, matrix);
            result.normalize();
            return result;
        }

        osg::Matrixf turnPalmAroundHandle(const osg::Matrixf& hand, const Palm& palm, osg::Vec3f shaft,
            osg::Vec3f normal, const osg::Vec3f& ahead)
        {
            normal -= shaft * (normal * shaft);
            if (normal.normalize() < .001f)
                return hand;
            if ((normal ^ shaft) * ahead < 0.f)
                shaft = -shaft;
            osg::Quat align;
            align.makeRotate(direction(palm.forward ^ palm.normal, hand), shaft);
            auto turned = hand * osg::Matrixf::rotate(align);
            const auto updated = direction(palm.normal, turned);
            const float roll = std::atan2(shaft * (updated ^ normal), updated * normal);
            return turned * osg::Matrixf::rotate(roll, shaft);
        }

        struct GripClearance
        {
            osg::Vec3f center, axis;
            float radius = 0.f;
            bool plane = false;
            const MWPhysics::GripSurface* surface = nullptr;
            osg::Vec3f origin;
            osg::Quat inverse;
            std::optional<osg::Vec3f> thumbTarget;
            enum class Thumb
            {
                Reach,
                Brace,
                Wrap
            };
            Thumb thumb = Thumb::Reach;
            bool corner = false;

            GripClearance() = default;
            GripClearance(osg::Vec3f c, osg::Vec3f a, float r, bool flat)
                : center(c)
                , axis(a)
                , radius(r)
                , plane(flat)
            {
            }

            // On a broad side the thumb braces the load. Fit the entire
            // chain as one gently curved arc. Projecting each short bone
            // independently can fold it back around a rim or a handle.
            std::array<osg::Vec3f, 3> fitThumb(const osg::Vec3f& base, const osg::Vec3f& along,
                const osg::Vec3f& normal, const osg::Vec3f& up, const std::array<float, 3>& lengths) const
            {
                const auto start = inverse * (base - origin);
                const auto forward = inverse * along;
                const auto inward = inverse * normal;
                const auto above = inverse * up;
                const auto bend = corner ? forward : inward;
                const auto across = corner ? inward : forward;
                std::array<osg::Vec3f, 3> best{};
                float cost = std::numeric_limits<float>::max();
                const bool wrap = thumb == Thumb::Wrap;
                // Place a bracing thumb on top of the seat. Proximity to
                // the vertical side alone also admits a dangling thumb.
                const bool seat = surface->support == MWPhysics::GripSurface::Support::Seat;
                const auto tip = seat ? inverse * (*thumbTarget - origin) : osg::Vec3f();
                const float curl = std::clamp(lengths[1] / (radius + .5f), .22f, .62f);
                float bestPitch = 0.f, bestYaw = 0.f;
                const auto evalArc = [&](float pitch, float yaw, std::array<osg::Vec3f, 3>& outTrial) {
                    const float rise = pitch + (wrap ? -.19f : seat ? 0.f : .12f);
                    const float angle = yaw + (seat ? .92f : .45f);
                    const auto flat = across * std::cos(angle) + bend * std::sin(angle);
                    const auto aim = flat * std::cos(rise) + above * std::sin(rise);
                    float score = .4f * std::abs(yaw) + (seat ? .35f : .75f) * std::abs(pitch);
                    auto p = start;
                    for (unsigned j = 0; j < outTrial.size() && score < cost; ++j)
                    {
                        auto tangent = aim + (bend - above * .5f) * (.18f * (float(j) - 1.f));
                        if (wrap)
                        {
                            // Oppose the fingers, sweeping around the
                            // neck towards the index finger. Independent
                            // projections can kink the tip away from it.
                            const float a = yaw + curl * (float(j) - .6f);
                            tangent = (inward * std::cos(a) + forward * std::sin(a)) * std::cos(rise)
                                + above * std::sin(rise);
                        }
                        tangent.normalize();
                        outTrial[j] = tangent;
                        const float middle = surface->clearance(p + tangent * (.5f * lengths[j]));
                        p += tangent * lengths[j];
                        const float gap = std::min(middle, surface->clearance(p));
                        score += seat
                            ? 12.f * std::max(.42f - gap, 0.f) + 6.f * std::max(gap - .65f, 0.f)
                            : 12.f * std::max(.88f - gap, 0.f) + .9f * std::max(gap - 1.05f, 0.f);
                    }
                    if (seat)
                        score += 10.f * (p - tip).length();
                    return score;
                };
                for (float pitch : (seat ? std::array<float, 3>{ -.70f, -.48f, -.25f } : std::array<float, 3>{ 0.f, .33f, -.29f }))
                    for (float yaw : { 0.f, -.21f, .22f, -.44f, .45f, -.68f, .67f, -.93f, -1.17f })
                    {
                        std::array<osg::Vec3f, 3> trial;
                        const float score = evalArc(pitch, yaw, trial);
                        if (score < cost)
                        {
                            cost = score;
                            best = trial;
                            bestPitch = pitch;
                            bestYaw = yaw;
                        }
                    }
                // Continuously refine the discrete grid winner so thumb bones never
                // snap by 12-19 degrees across a single clearance threshold.
                float pitchStep = .16f, yawStep = .11f;
                for (int iter = 0; iter < 4; ++iter)
                {
                    const float cp = bestPitch, cy = bestYaw;
                    for (float dp : { -pitchStep, 0.f, pitchStep })
                        for (float dy : { -yawStep, 0.f, yawStep })
                        {
                            if (dp == 0.f && dy == 0.f)
                                continue;
                            const float tp = std::clamp(cp + dp, seat ? -.95f : -.55f, seat ? 0.f : .55f);
                            const float ty = std::clamp(cy + dy, -1.35f, .85f);
                            std::array<osg::Vec3f, 3> trial;
                            const float score = evalArc(tp, ty, trial);
                            if (score < cost)
                            {
                                cost = score;
                                best = trial;
                                bestPitch = tp;
                                bestYaw = ty;
                            }
                        }
                    pitchStep *= .5f;
                    yawStep *= .5f;
                }
                for (auto& tangent : best)
                    tangent = inverse.inverse() * tangent;
                return best;
            }

            // Project a penetrating segment onto the local tangent. The
            // authored curl range alone cannot clear some lids and handles.
            void fitSegment(osg::Matrixf& pose, const osg::Vec3f& segment, float pad,
                const osg::Vec3f& previous, float limit) const
            {
                if (!surface)
                    return;
                const auto start = inverse * (osg::Vec3f(pose.getTrans()) - origin);
                auto along = inverse * osg::Matrixf::transform3x3(segment, pose);
                const float length = along.normalize();
                if (length < .001f)
                    return;
                const auto original = along;
                for (int pass = 0; pass < 6; ++pass)
                {
                    float worst = .01f;
                    osg::Vec3f offset;
                    for (float fraction : { .44f, .75f, 1.f })
                    {
                        const float reach = length * fraction;
                        osg::Vec3f outward;
                        const float depth = pad - surface->clearance(start + along * reach, &outward);
                        if (depth > worst)
                        {
                            worst = depth;
                            offset = outward * (depth / reach);
                        }
                    }
                    if (worst <= .01f)
                        break;
                    // Rotate the segment, preserving phalanx length. Pushing
                    // along its own axis can never clear a bottle neck.
                    const float amount = offset.normalize();
                    const float component = along * offset;
                    auto tangent = along - offset * component;
                    if (tangent.normalize() < .001f)
                        break;
                    const float normal = std::clamp(component + amount, -.99f, .99f);
                    auto candidate = tangent * std::sqrt(1.f - normal * normal) + offset * normal;
                    if (original * candidate < .36f)
                    {
                        auto direction = candidate - original * (original * candidate);
                        if (direction.normalize() < .001f)
                            break;
                        candidate = original * .36f + direction * std::sqrt(1.f - .36f * .36f);
                    }
                    along = candidate;
                }
                // Score the reachable direction. Clamping a good but
                // unreachable candidate afterwards can put the fingertip
                // straight back through the edge of a plate.
                const auto parent = inverse * previous;
                const auto reachable = [&](const osg::Vec3f& dir) {
                    if (parent.length2() < .5f || parent * dir >= std::cos(limit))
                        return dir;
                    auto tangent = dir - parent * (parent * dir);
                    return tangent.normalize() > .001f ? parent * std::cos(limit) + tangent * std::sin(limit) : parent;
                };
                along = reachable(along);
                // Around a sharp lip the nearest face can switch as the
                // fingertip moves. Recover a feasible nearby direction when
                // the projection alone has converged to the wrong side.
                const auto gap = [&](const osg::Vec3f& dir) {
                    const auto end = dir * length;
                    return std::min({ surface->clearance(start + end * .40f), surface->clearance(start + end * .72f),
                        surface->clearance(start + end) });
                };
                if (gap(along) < pad - .08f)
                {
                    const osg::Vec3f basis = std::abs(original.z()) < .8f ? osg::Vec3f(0, 0, 1) : osg::Vec3f(0, 1, 0);
                    auto u = original ^ basis;
                    u.normalize();
                    const auto v = original ^ u;
                    float score = std::min(gap(along), pad) + .25f * (along * original);
                    float bestAngle = 0.f, bestPhi = 0.f;
                    bool ringImproved = false;
                    for (int ring = 1; ring <= 4 && score < pad + .24f; ++ring)
                    {
                        const float angle = float(ring) * .28f;
                        for (int i = 0; i < 8; ++i)
                        {
                            const float phi = float(i) * float(osg::PI_4);
                            const auto trial = reachable(
                                original * std::cos(angle) + (u * std::cos(phi) + v * std::sin(phi)) * std::sin(angle));
                            const float quality = std::min(gap(trial), pad) + .25f * (trial * original);
                            if (quality > score)
                            {
                                score = quality;
                                along = trial;
                                bestAngle = angle;
                                bestPhi = phi;
                                ringImproved = true;
                            }
                        }
                    }
                    // Continuously refine the ring-search winner to prevent 16/45-degree flips.
                    if (ringImproved)
                    {
                        float angleStep = .14f, phiStep = float(osg::PI_4) * .5f;
                        for (int iter = 0; iter < 4; ++iter)
                        {
                            const float ca = bestAngle, cp = bestPhi;
                            for (float da : { -angleStep, 0.f, angleStep })
                                for (float dp : { -phiStep, 0.f, phiStep })
                                {
                                    if (da == 0.f && dp == 0.f)
                                        continue;
                                    const float ta = std::clamp(ca + da, 0.f, 1.25f);
                                    const float tp = cp + dp;
                                    const auto trial = reachable(
                                        original * std::cos(ta) + (u * std::cos(tp) + v * std::sin(tp)) * std::sin(ta));
                                    const float quality = std::min(gap(trial), pad) + .25f * (trial * original);
                                    if (quality > score)
                                    {
                                        score = quality;
                                        along = trial;
                                        bestAngle = ta;
                                        bestPhi = tp;
                                    }
                                }
                            angleStep *= .5f;
                            phiStep *= .5f;
                        }
                    }
                }
                if ((along - original).length2() > 1e-6f)
                {
                    const auto rotation = inverse.inverse();
                    osg::Quat align;
                    align.makeRotate(rotation * original, rotation * along);
                    const auto t = pose.getTrans();
                    pose = pose * osg::Matrixf::rotate(align);
                    pose.setTrans(t);
                }
            }

            float overlap(const osg::Vec3f& start, const osg::Vec3f& along, float length) const
            {
                if (surface)
                {
                    const auto a = inverse * (start - origin);
                    const auto b = inverse * along * length;
                    // Sample the pad as well as the tip. A plane through the
                    // palm alone misses rims, sloping lids and bottle necks.
                    return std::max(0.f,
                        .68f
                            - std::min({ surface->clearance(a + b * .33f), surface->clearance(a + b * .67f),
                                surface->clearance(a + b) }));
                }
                const auto delta = start - center;
                if (plane)
                    return std::max(0.f, delta * axis + std::max(0.f, along * axis) * length + .35f);
                const auto radial = delta - axis * (delta * axis);
                const auto travel = along - axis * (along * axis);
                const float closest = std::clamp(-float(radial * travel) / std::max(.001f, travel.length2()), 0.f, length);
                return std::max(0.f, radius - (radial + travel * closest).length());
            }
        };

        template <class Apply>
        void curlGripFingers(const Animation::NodeMap& nodes, const char* prefix, const osg::Matrixf& hand,
            const Palm& palm, float curl, const GripClearance& clearance, const Apply& apply)
        {
            const auto forward = direction(palm.forward, hand);
            const auto normal = direction(palm.normal, hand);
            const auto lateral = forward ^ normal;
            const std::array<float, 3> open{ 9.f, 20.f, 31.f }, closed{ 63.f, 121.f, 172.f };
            for (unsigned finger = 1; finger <= 4; ++finger)
            {
                const std::string root = std::string(prefix) + std::to_string(finger);
                osg::Matrixf parent = hand;
                osg::Vec3f previous;
                for (unsigned joint = 0; joint < 3; ++joint)
                {
                    const auto bone = nodes.find(joint ? root + std::to_string(joint) : root);
                    if (bone == nodes.end())
                        break;
                    const osg::Matrixf local = bone->second->getMatrix();
                    const osg::Matrixf world = local * parent;
                    const auto child = nodes.find(root + std::to_string(joint + 1));
                    const osg::Vec3f segment = child != nodes.end()
                        ? osg::Vec3f(child->second->getMatrix().getTrans()) : osg::Vec3f(1, 0, 0);
                    const auto axis = direction(segment, world);
                    const float current = std::atan2(axis * normal, axis * forward);
                    const float target = osg::DegreesToRadians(open[joint] + (closed[joint] - open[joint]) * curl);
                    const float maxDelta = (curl > .85f && !clearance.surface) ? 1.35f : .9f;
                    const auto ideal = std::clamp(std::remainder(target - current, float(2 * osg::PI)), -.9f, maxDelta);
                    float delta = ideal;
                    if (clearance.radius > 0.f || clearance.plane || clearance.surface)
                    {
                        const float length = osg::Matrixf::transform3x3(segment, world).length() + .55f;
                        const auto evalTrial = [&](float trial) {
                            const auto along = osg::Quat(trial, lateral) * axis;
                            const float ov = clearance.overlap(world.getTrans(), along, length);
                            return std::pair{ std::abs(trial - ideal) + (clearance.surface ? 5.f : 12.f) * ov, ov };
                        };
                        float bestScore = std::numeric_limits<float>::infinity();
                        const int steps = clearance.surface ? 10 : 12;
                        const float stepSize = clearance.surface ? .12f : .07f;
                        for (int i = 0; i <= 2 * steps; ++i)
                        {
                            const int step = clearance.surface ? (i % 2 ? -(i + 1) / 2 : i / 2) : i - steps;
                            const float trial = std::clamp(ideal + float(step) * stepSize, -.9f, maxDelta);
                            const auto [score, ov] = evalTrial(trial);
                            if (score < bestScore)
                            {
                                bestScore = score;
                                delta = trial;
                                if (bestScore < .001f)
                                    break;
                            }
                        }
                        // Refine discretely chosen angle with continuous bisection toward ideal
                        // so fingers never staircase-jump by 0.07/0.12 rad across contact edges.
                        if (std::abs(delta - ideal) > .001f)
                        {
                            const float dir = ideal > delta ? 1.f : -1.f;
                            float lo = delta;
                            float hi = std::clamp(delta + dir * stepSize, -.9f, maxDelta);
                            if (dir > 0.f ? (hi > ideal) : (hi < ideal))
                                hi = ideal;
                            if (std::abs(hi - lo) > .001f)
                            {
                                float bestAngle = lo;
                                float bestRefined = bestScore;
                                const auto [hiScore, hiOv] = evalTrial(hi);
                                if (hiScore < bestRefined)
                                {
                                    bestRefined = hiScore;
                                    bestAngle = hi;
                                }
                                float a = lo, b = hi;
                                for (int iter = 0; iter < 7; ++iter)
                                {
                                    const float mid = (a + b) * .5f;
                                    const auto [mScore, mOv] = evalTrial(mid);
                                    if (mScore < bestRefined)
                                    {
                                        bestRefined = mScore;
                                        bestAngle = mid;
                                    }
                                    if (mOv <= .001f)
                                        a = mid;
                                    else
                                        b = mid;
                                }
                                delta = bestAngle;
                            }
                        }
                    }
                    osg::Matrixf bent = world * osg::Matrixf::rotate(delta, lateral);
                    bent.setTrans(world.getTrans());
                    clearance.fitSegment(bent, segment, .73f, previous, joint == 1 ? 1.32f : 1.08f);
                    if (clearance.surface)
                        previous = direction(segment, bent);
                    osg::Matrixf result = bent * osg::Matrixf::inverse(parent);
                    result.setTrans(local.getTrans());
                    apply(bone->second.get(), result);
                    parent = bent;
                }
            }
        }

        template <class Apply>
        void closeGripThumb(const Animation::NodeMap& nodes, const char* prefix, const osg::Matrixf& hand,
            const Palm& palm, float thickness, float maxTurn, const GripClearance& clearance, const Apply& apply)
        {
            const auto normal = direction(palm.normal, hand);
            const auto along = direction(palm.forward, hand);
            const auto axis = along ^ normal;
            const auto thumb = nodes.find(std::string(prefix) + "0");
            if (thumb == nodes.end())
                return;
            const auto side
                = (osg::Vec3f(thumb->second->getMatrix().getTrans()) - palm.center) * (palm.forward ^ palm.normal) > 0.f
                ? 1.f
                : -1.f;
            const auto knuckles = palm.center * hand;
            const auto shaftAtHand
                = clearance.center + clearance.axis * ((knuckles - clearance.center) * clearance.axis);
            const float outerRadius = std::max(thickness, clearance.radius);
            const bool cylinderWrap = !clearance.surface && !clearance.plane && clearance.radius > 0.f
                && !clearance.thumbTarget;
            const osg::Vec3f target = clearance.thumbTarget.value_or(
                (clearance.plane ? knuckles + along * 2.f + normal * .45f
                                 : shaftAtHand + normal * (thickness * .56f + .1f) + along * (thickness * .74f))
                + axis * (side * 1.45f));
            osg::Matrixf parent = hand;
            const std::array<std::string, 3> names{ std::string(prefix) + "0", std::string(prefix) + "01",
                std::string(prefix) + "02" };
            osg::Vec3f previous;
            std::array<osg::Vec3f, 3> brace{};
            const bool fitChain = clearance.thumb != GripClearance::Thumb::Reach;
            if (fitChain)
            {
                std::array<float, 3> lengths{ 1.f, 1.f, 1.f };
                for (unsigned joint = 0; joint + 1 < names.size(); ++joint)
                    if (const auto next = nodes.find(names[joint + 1]); next != nodes.end())
                        lengths[joint] = next->second->getMatrix().getTrans().length();
                brace = clearance.fitThumb(
                    osg::Vec3f(thumb->second->getMatrix().getTrans()) * hand, along, normal, axis * side, lengths);
            }
            for (unsigned joint = 0; joint < names.size(); ++joint)
            {
                const auto bone = nodes.find(names[joint]);
                if (bone == nodes.end())
                    break;
                const osg::Matrixf local = bone->second->getMatrix();
                const osg::Matrixf world = local * parent;
                const osg::Vec3f jointTarget = cylinderWrap
                    ? (joint == 0
                              ? shaftAtHand - normal * (outerRadius * 1.05f) + along * (outerRadius * .15f)
                                  + axis * (side * 1.25f)
                              : shaftAtHand - normal * (outerRadius * .35f) + along * (outerRadius * 1.35f)
                                  + axis * (side * .85f))
                    : target;
                auto desired = fitChain ? brace[joint] : jointTarget - world.getTrans();
                if (desired.normalize() < .001f)
                    break;
                const auto child = joint + 1 < names.size() ? nodes.find(names[joint + 1]) : nodes.end();
                const osg::Vec3f segment
                    = child != nodes.end() ? osg::Vec3f(child->second->getMatrix().getTrans()) : osg::Vec3f(1, 0, 0);
                const auto axisTurn = direction(segment, world);
                osg::Quat alignment, turn;
                alignment.makeRotate(axisTurn, desired);
                const float angle = std::acos(std::clamp(axisTurn * desired, -1.f, 1.f));
                if (fitChain)
                {
                    turn.slerp(std::min(1.f, maxTurn / .65f), osg::Quat(), alignment);
                    osg::Matrixf bent = world * osg::Matrixf::rotate(turn);
                    bent.setTrans(world.getTrans());
                    osg::Matrixf result = bent * osg::Matrixf::inverse(parent);
                    result.setTrans(local.getTrans());
                    apply(bone->second.get(), result);
                    parent = bent;
                    continue;
                }
                const float ideal = std::min(1.f, maxTurn / std::max(.001f, angle));
                const float length = osg::Matrixf::transform3x3(segment, world).length() + .55f;
                const float overlapWeight = clearance.surface ? 5.f : 12.f;
                const auto evalWeight = [&](float trial) {
                    osg::Quat sample;
                    sample.slerp(trial, osg::Quat(), alignment);
                    const float ov = clearance.overlap(world.getTrans(), sample * axisTurn, length);
                    return std::pair{ (ideal - trial) * angle + overlapWeight * ov, ov };
                };
                float bestScore = std::numeric_limits<float>::infinity(), weight = ideal;
                const unsigned steps = clearance.surface ? 10u : 24u;
                for (unsigned step = 0; step <= steps; ++step)
                {
                    const float trial = ideal * (1.f - float(step) / float(steps));
                    const auto [score, ov] = evalWeight(trial);
                    if (score < bestScore)
                    {
                        bestScore = score;
                        weight = trial;
                    }
                }
                if (weight < ideal - .001f)
                {
                    float a = weight;
                    float b = std::min(ideal, weight + ideal / float(steps));
                    for (int iter = 0; iter < 7; ++iter)
                    {
                        const float mid = (a + b) * .5f;
                        const auto [mScore, mOv] = evalWeight(mid);
                        if (mScore < bestScore)
                        {
                            bestScore = mScore;
                            weight = mid;
                        }
                        if (mOv <= .001f)
                            a = mid;
                        else
                            b = mid;
                    }
                }
                turn.slerp(weight, osg::Quat(), alignment);
                osg::Matrixf bent = world * osg::Matrixf::rotate(turn);
                bent.setTrans(world.getTrans());
                clearance.fitSegment(bent, segment, .85f, previous, 1.f);
                if (clearance.surface)
                    previous = direction(segment, bent);
                osg::Matrixf result = bent * osg::Matrixf::inverse(parent);
                result.setTrans(local.getTrans());
                apply(bone->second.get(), result);
                parent = bent;
            }
        }

        // A low load can hit the next riser before the player steps up.
        // Probe with its actual oriented hull, leaving room for walking bob.
        // An empty result means the bottom is already well above the feet.
        template <class Sweep>
        std::optional<osg::Vec3f> stepOffset(const MWPhysics::HeldObjectGrip& grip, const osg::Vec3f& origin,
            const osg::Quat& rotation, const osg::Vec3f& ahead, float feetZ, const Sweep& sweep)
        {
            constexpr float clearance = 22.f;
            const osg::Vec3f vertical(0, 0, 1);
            const auto axis = rotation.inverse() * vertical;
            float height = (origin + rotation * grip.center).z() - feetZ;
            for (unsigned i = 0; i < 3; ++i)
                height -= std::abs(axis[i]) * grip.half[i];
            if (height >= clearance)
                return std::nullopt;

            osg::Vec3f normal;
            osg::Vec3f forward(ahead.x(), ahead.y(), 0.f);
            const auto probe = origin + forward * clearance;
            constexpr float start = 2.f * clearance;
            constexpr float margin = 4.f;
            const float floor = sweep(probe + vertical * start, probe - vertical * margin, rotation, &normal);
            if (floor <= 0.f || floor >= 1.f || normal.z() <= .65f)
                return osg::Vec3f();

            // Looking down, a vertical lift also brings the rim toward the
            // face. Extend the arms a little to preserve space for the wrists.
            const float lift = std::min(clearance - height, (1.f - floor) * (start + margin));
            const float along = forward.normalize();
            const float reach = std::clamp((-ahead.z() * lift - 17.f) / std::max(.1f, along), 0.f, 24.f);
            return vertical * lift + forward * reach;
        }

        osg::Quat alignObject(const MWPhysics::HeldObjectGrip& grip, osg::Vec3f length, osg::Vec3f depth)
        {
            if (length.normalize() < 1e-4f)
                length = osg::Vec3f(0, 1, 0);
            depth -= length * (length * depth);
            if (depth.normalize() < 1e-4f)
            {
                depth = length ^ osg::Vec3f(0, 0, 1);
                if (depth.normalize() < 1e-4f)
                    depth = length ^ osg::Vec3f(1, 0, 0);
                depth.normalize();
            }
            std::array<osg::Vec3f, 3> axes;
            const int a = grip.lengthAxis, b = grip.depthAxis, c = 3 - a - b;
            axes[a] = length;
            axes[b] = depth;
            axes[c] = (a + 1) % 3 == b ? length ^ depth : depth ^ length;
            return osg::Matrixf(axes[0].x(), axes[0].y(), axes[0].z(), 0.f,
                axes[1].x(), axes[1].y(), axes[1].z(), 0.f,
                axes[2].x(), axes[2].y(), axes[2].z(), 0.f, 0.f, 0.f, 0.f, 1.f)
                .getRotate();
        }

        osg::Matrixf limitGripWrist(osg::Matrixf hand, const osg::Matrixf& forearm,
            const osg::Matrixf& authoredHand, const Palm& palm, bool holdsStrap)
        {
            const osg::Vec3f wrist = hand.getTrans();
            auto fore = wrist - osg::Vec3f(forearm.getTrans());
            if (fore.normalize() < .001f)
                return hand;
            const auto along = direction(palm.forward, hand);
            const auto normal = direction(palm.normal, hand);
            const auto side = along ^ normal;
            const float maxFlex = holdsStrap ? .52f : .63f;
            const float maxSideways = holdsStrap ? .29f : .36f;
            const float flex = std::clamp(std::atan2(fore * normal, fore * along), -maxFlex, maxFlex);
            const float sideways = std::clamp(std::asin(std::clamp(fore * side, -1.f, 1.f)), -maxSideways, maxSideways);
            const auto feasible = (along * std::cos(flex) + normal * std::sin(flex)) * std::cos(sideways)
                + side * std::sin(sideways);
            osg::Quat swing;
            swing.makeRotate(feasible, fore);
            hand *= osg::Matrixf::rotate(swing);
            auto from = direction(palm.normal, authoredHand);
            auto to = direction(palm.normal, hand);
            from -= fore * (fore * from);
            to -= fore * (fore * to);
            if (from.normalize() > .001f && to.normalize() > .001f)
            {
                const float twist = std::atan2(fore * (from ^ to), from * to);
                hand *= osg::Matrixf::rotate(std::clamp(twist, -.76f, .76f) - twist, fore);
            }
            hand.setTrans(wrist);
            return hand;
        }

        // A palm turning over a lid needs pronation at the forearm. Turning
        // only the wrist leaves the outside fingers balanced on the rim.
        osg::Matrixf rollForearm(GripArm& arm, osg::Matrixf forearm, const Palm& palm, const osg::Matrixf& goal)
        {
            const osg::Matrixf authored = arm.source[2] * forearm;
            const osg::Vec3f elbow = forearm.getTrans();
            auto axis = osg::Vec3f(authored.getTrans()) - elbow;
            if (axis.normalize() < .001f)
                return forearm;
            auto normal = direction(palm.normal, authored);
            auto desired = direction(palm.normal, goal);
            normal -= axis * (normal * axis);
            desired -= axis * (desired * axis);
            if (normal.normalize() < .001f || desired.normalize() < .001f)
                return forearm;
            const float twist = std::atan2(axis * (normal ^ desired), normal * desired);
            const float angle = std::clamp(twist * .75f, -1.32f, 1.32f);
            forearm *= osg::Matrixf::rotate(angle, axis);
            forearm.setTrans(elbow);
            arm.result[1] = forearm * osg::Matrixf::inverse(arm.result[0] * arm.parent);
            arm.result[1].setTrans(arm.source[1].getTrans());
            return forearm;
        }

        osg::Matrixf fitPalmToUprightShaft(const osg::Matrixf& authoredHand, const osg::Matrixf& forearm,
            const Palm& palm, const osg::Vec3f& shaft)
        {
            const osg::Vec3f wrist = authoredHand.getTrans();
            auto forward = wrist - osg::Vec3f(forearm.getTrans());
            auto normal = shaft ^ forward;
            if (forward.normalize() < .001f || normal.normalize() < .001f)
                return authoredHand;

            // A neutral wrist can turn about the forearm to put its palm across the shaft.
            osg::Quat align;
            align.makeRotate(direction(palm.forward, authoredHand), forward);
            auto hand = authoredHand * osg::Matrixf::rotate(align);
            const auto authoredNormal = direction(palm.normal, hand);
            if (normal * authoredNormal < 0.f)
                normal = -normal;
            const float twist = std::atan2(forward * (authoredNormal ^ normal), authoredNormal * normal);
            hand *= osg::Matrixf::rotate(std::clamp(twist, -.99f, .99f), forward);
            hand.setTrans(wrist);
            return hand;
        }
    }

    bool NpcAnimation::reapplyHeldGripPose(const osg::FrameStamp& frameStamp)
    {
        if (mHeldGripDisplayPose.empty() || !std::all_of(mHeldGripDisplayPose.begin(), mHeldGripDisplayPose.end(),
                [](const auto& entry) { return entry.first.valid(); }))
            return false;
        for (const auto& [bone, pose] : mHeldGripDisplayPose)
        {
            mHeldGripSourcePose.emplace_back(bone, bone->getMatrix());
            bone->setMatrix(pose);
        }
        updateWeaponPose(frameStamp);
        return true;
    }

    NpcAnimation::HeldGripResult NpcAnimation::fitHeldObjectGrip(const MWPhysics::HeldObjectGrip& grip,
        const osg::Matrixf& pickupTransform,
        const osg::Vec3f& eye, const osg::Quat& view,
        const std::function<float(const osg::Vec3f&, const osg::Vec3f&, const osg::Quat&, osg::Vec3f*)>& sweep,
        const std::function<bool(const osg::Vec3f&, const osg::Quat&, osg::Vec3f*)>& clear,
        const osg::FrameStamp& frameStamp, osg::Vec3f& position, osg::Quat& rotation, bool& lifted,
        float realDuration)
    {
        if (mViewMode != VM_FirstPerson || !mObjectRoot)
            return HeldGripResult::Waiting;

        const auto updateBounds = [&] { updateWeaponPose(frameStamp); };

        const std::string throwAnim = grip.meleeWeapon ? "brutal_throw_weapon"
            : (grip.dual ? "brutal_throw_dual" : "brutal_throw_solo");
        const bool throwing = isPlaying(throwAnim);
        const std::string grab = grip.meleeWeapon ? "brutal_grab_weapon"
            : (grip.dual ? "brutal_grab_dual" : "brutal_grab_solo");
        const float time = getCurrentTime(grab);
        const float pickupStart = getTextKeyTime(grab + ": pickup start");
        const float pickupContact = getTextKeyTime(grab + ": pickup contact");
        const float pickupStop = getTextKeyTime(grab + ": pickup stop");
        const bool animatedPickup = pickupStart >= 0.f && pickupContact > pickupStart && pickupStop > pickupContact;
        if (animatedPickup && time < pickupStart && !throwing)
        {
            // After pocket-take cancels its grab clip, keep the already-stowed item
            // hidden during the one-frame handoff until BrutalTakeCommit removes it.
            if (grip.pocketTake && mHeldGripPocketStowDone)
            {
                mHeldGripVisibility = 0.f;
                setHeldGripHidden(true);
            }
            return HeldGripResult::Waiting;
        }
        const auto ease = [](float value) {
            const float t = std::clamp(value, 0.f, 1.f);
            return t * t * (3.f - 2.f * t);
        };
        const bool picking = animatedPickup && time < pickupStop && !throwing;
        const float pickupWeight = picking ? ease((time - pickupContact) / (pickupStop - pickupContact)) : 1.f;
        const float reachWeight = picking
            ? ease((time - pickupStart) / (pickupContact - pickupStart)) * (1.f - pickupWeight) : 0.f;
        const float graspWeight = picking ? ease((time - pickupStart) / (pickupContact - pickupStart) - .5f) : 1.f;
        lifted = !picking || time > pickupContact;

        // Pocket-take (Activate / E): seamlessly continue pulling the item inward and
        // downward into the body/pocket right out of the lift arc with zero pause.
        const float stowStart = animatedPickup ? pickupContact + (pickupStop - pickupContact) * .72f : 0.f;
        constexpr float stowDuration = .26f;
        const float stowWeight = grip.pocketTake && animatedPickup && !throwing
            ? ease((time - stowStart) / stowDuration) : 0.f;
        const bool stowing = grip.pocketTake && stowWeight > 0.f;
        if (picking || stowing)
        {
            mHeldGripVisibility = 1.f;
            mHeldGripVisibilityTarget = 1.f;
            mHeldGripHidden = false;
        }
        mHeldGripPocketStowed = grip.pocketTake && stowWeight >= .85f;
        if (mHeldGripPocketStowed)
            mHeldGripPocketStowDone = true;
        else if (!grip.pocketTake || picking)
            mHeldGripPocketStowDone = false;

        const float raise = getTextKeyTime(grab + ": raise start");
        const float raised = getTextKeyTime(grab + ": raise stop");
        const float rawRaiseProgress = raise >= 0.f && raised > raise && time >= raise && time <= raised + .001f
            ? std::clamp((time - raise) / (raised - raise), 0.f, 1.f)
            : 0.f;
        if (picking)
            mHeldRaiseProgress = 0.f;
        else if (throwing)
            mHeldRaiseProgress = 1.f;
        else if (rawRaiseProgress >= mHeldRaiseProgress)
            mHeldRaiseProgress = rawRaiseProgress;
        else
        {
            // Smoothly unwind throw-windup pose on RMB cancel in sync with the arm blend
            // so the held item never snaps 90 degrees in a single frame.
            const float stepDt = realDuration >= 0.f ? std::clamp(realDuration, 0.f, .05f) : (1.f / 60.f);
            mHeldRaiseProgress = std::max(rawRaiseProgress, mHeldRaiseProgress - stepDt / .24f);
        }
        const float raiseWeight = ease(mHeldRaiseProgress);
        const float holdWeight = throwing ? 0.f : (1.f - raiseWeight) * pickupWeight;
        const float overheadWeight = throwing ? 1.f : raiseWeight;
        using Support = MWPhysics::GripSurface::Support;
        const bool broad = grip.surface && grip.surface->broad();
        const bool seat = broad && grip.surface->support == Support::Seat;
        const bool sides = seat || (broad && grip.surface->support == Support::Sides);
        const bool cradle = broad && grip.surface->support == Support::Cradle;
        const bool bottom = cradle || (broad && grip.surface->support == Support::Base);
        const bool wide = sides && grip.span > 22.f;
        const float cornerDepth = sides ? grip.contact.y() - grip.center.y() + grip.half.y() : 0.f;
        const bool corner = sides && cornerDepth < 3.f && std::abs(grip.surface->pads[0].inward.y()) < .12f;
        const auto padOffset = [&](const MWPhysics::GripSurface::Contact& pad) {
            if (sides)
                return osg::Vec3f((pad.point.x() > grip.center.x() ? pad.standOff : -pad.standOff), -2.05f, 0.f);
            if (cradle)
                return osg::Vec3f(0.f, 1.5f, -1.34f);
            const float rest = .5f * (grip.surface->pads[0].standOff + grip.surface->pads[1].standOff);
            return osg::Vec3f(0.f, -.55f, bottom ? -rest : rest);
        };
        const bool overheadTilt = grip.dual && !grip.shaft && !grip.shieldStraps && !grip.meleeWeapon;
        constexpr float maxOverheadSpan = 20.f;
        const float dualSpan = overheadTilt && !broad
            ? grip.span + (std::min(grip.span, maxOverheadSpan) - grip.span) * overheadWeight
            : grip.span;
        float overheadSupport = 0.f;
        if (overheadTilt && !grip.shield && !broad && overheadWeight > 0.f)
        {
            const float ratio = grip.span > .001f ? std::clamp(dualSpan / grip.span, 0.f, 1.f) : 1.f;
            const float underSurface = grip.half[grip.depthAxis] * std::sqrt(std::max(0.f, 1.f - ratio * ratio));
            const float bulkClearance = std::max(0.f, grip.half[grip.depthAxis] - 18.f);
            overheadSupport = std::max(underSurface, bulkClearance) * overheadWeight;
        }
        const auto& nodes = getNodeMap();
        const bool wrapsShaft = grip.narrowEnd || grip.shaft;
        const bool uprightPole = grip.uprightShaft && !grip.meleeWeapon;
        const bool fists = grip.shaft || grip.shieldStraps || grip.firmGrip;
        const float shaftOffset = grip.shaft ? grip.thickness + (grip.uprightShaft ? .38f : 1.0f) : 0.f;
        const float shaftSign = grip.uprightShaft && !grip.uprightLight
            && grip.contact[grip.lengthAxis] > grip.center[grip.lengthAxis]
            ? -1.f : 1.f;
        const float shieldOffset = grip.shield && !grip.shieldStraps ? grip.shieldDepth + 1.65f : 0.f;
        const auto& strapRadius = grip.shieldGripRadii;
        const auto shieldCenter = (grip.shieldGrips[0] + grip.shieldGrips[1]) * .5f;
        const auto pivot = grip.meleeWeapon ? grip.weaponHandle : (grip.shieldStraps ? shieldCenter : grip.contact);
        const std::array<Palm, 2> palms{
            palmGeometry(nodes, "Bip01 R Finger", wrapsShaft || grip.meleeWeapon, fists || grip.meleeWeapon),
            palmGeometry(nodes, "Bip01 L Finger", wrapsShaft && !grip.meleeWeapon, fists && !grip.meleeWeapon) };
        const auto rightHand = getBoneWorldMatrix("Bip01 R Hand");
        const auto leftHand = grip.dual ? getBoneWorldMatrix("Bip01 L Hand") : std::optional<osg::Matrixf>();
        if (!rightHand || (grip.dual && !leftHand))
            return HeldGripResult::Waiting;

        std::array<osg::Matrixf, 2> original{ *rightHand, leftHand.value_or(osg::Matrixf()) };
        // At exterior coordinates a float step can be large enough to flip
        // a fingertip between two sides of a triangle. Solve close to the eye,
        // adding the world origin only for collision queries and placement.
        for (auto& hand : original)
            hand.setTrans(osg::Vec3f(hand.getTrans()) - eye);
        auto goals = original;
        const osg::Vec3f up = view * osg::Vec3f(0, 0, 1);
        const osg::Vec3f ahead = view * osg::Vec3f(0, 1, 0);
        const osg::Vec3f screenRight = view * osg::Vec3f(1, 0, 0);
        const bool stem = grip.surface && grip.narrowEnd && grip.lengthAxis == 2;
        const bool neck = stem && grip.surface->bottleNeck;
        osg::Vec3f lateral, depth, center;
        const auto soloPose = [&](const osg::Matrixf& hand) {
            const auto normal = direction(palms[0].normal, hand);
            if (grip.head)
            {
                // Keep the neck supported by the solved palm and use the eye
                // and its screen-up direction to orient the visible face.
                const auto support = palms[0].center * hand + normal * .35f;
                auto facing = -(support + up * (grip.center - grip.contact).length());
                if (facing.normalize() < .001f || std::abs(facing * up) > .98f)
                    facing = -ahead;
                osg::Quat look;
                look.makeRotate(grip.headForward, facing);
                const auto crown = look * grip.headUp;
                const float roll = std::atan2(facing * (crown ^ up), crown * up);
                rotation = look * osg::Quat(roll, facing);
                position = support - rotation * grip.contact;
                return;
            }
            const auto along = direction(palms[0].forward, hand);
            osg::Vec3f length = along;
            if (grip.paperSheet)
            {
                // Sandwich the right edge between flat supporting fingers 100% BEHIND the sheet
                // and the visible thumb pad pressing on TOP/FRONT (+normal).
                rotation = alignObject(grip, along, normal);
                position = palms[0].center * hand + along * 1.15f + normal * 2.20f - rotation * grip.contact;
                return;
            }
            if (grip.throwingStar)
            {
                // Exact flat-pinch geometry proven on paperSheet: flat fingers 100% behind
                // the steel back face, thumb pad pressing squarely onto the front face.
                rotation = alignObject(grip, along, normal);
                position = palms[0].center * hand + along * 1.15f + normal * 2.35f - rotation * grip.contact;
                return;
            }
            if (grip.narrowEnd)
            {
                length = along ^ normal;
                // Point the broad end above the fist. A bottle held by
                // the neck is inverted, a goblet held by its stem stays
                // upright. Arrows/bolts/tools orient strictly tip-upward.
                if (grip.endUpSign != 0)
                {
                    if (length * up < 0.f)
                        length = -length;
                    if (grip.endUpSign < 0)
                        length = -length;
                }
                else if (stem ? neck : grip.contact[grip.lengthAxis] < grip.center[grip.lengthAxis])
                    length = -length;
            }
            rotation = alignObject(grip, length, normal);
            if (grip.pinchGrip)
            {
                // Seat thin projectile shafts well inside the closed fist pocket (-normal)
                // so all four curled fingertips cleanly occlude the shaft from index to pinky.
                position = palms[0].center * hand + along * .25f - normal * .15f - rotation * grip.contact;
                return;
            }
            const bool thinShaft = grip.narrowEnd && grip.firmGrip && grip.thickness < .8f;
            const float rest = grip.narrowEnd
                ? (thinShaft ? .52f
                    : grip.isCrossbow ? grip.thickness * .35f
                    : grip.thickness + (grip.firmGrip ? .15f : .35f))
                : grip.surface && grip.depthAxis == 2 ? grip.surface->pads[0].standOff
                                                      : .35f;
            const osg::Vec3f tuck = thinShaft ? (along * .35f) : osg::Vec3f();
            position = palms[0].center * hand + normal * rest + tuck - rotation * grip.contact;
        };

        const auto poseMeleeWeapon = [&](const std::array<osg::Matrixf, 2>& handMats) {
            const auto rNormal = direction(palms[0].normal, handMats[0]);
            const auto lNormal = direction(palms[1].normal, handMats[1]);
            // Seat the measured handle axis cleanly inside the closed right fist, and seat
            // the measured underside of the blade/shaft (+Z flat) flush on top of the open left palm.
            const auto rightAnchor = palms[0].center * handMats[0] + rNormal * (grip.weaponHandleRadius + .55f);
            const auto leftPalmSurface = palms[1].center * handMats[1]
                + lNormal * 2.15f + direction(palms[1].forward, handMats[1]) * .35f;
            const auto leftContact = leftPalmSurface + lNormal * (grip.weaponSupportThickness + .25f);

            auto holdDir = leftContact - rightAnchor;
            if (holdDir.normalize() < .001f)
                holdDir = -screenRight;
            // Pitch the tip clearly upward during windup so perspective shows a level/high-aimed
            // spear silhouette instead of drooping downward; snap onto the sightline during throw.
            auto aimDir = ahead + up * (throwing ? .04f : .22f);
            aimDir.normalize();

            osg::Quat swing, partial;
            swing.makeRotate(holdDir, aimDir);
            partial.slerp(overheadWeight, osg::Quat(), swing);
            osg::Vec3f axisY = partial * holdDir;
            if (axisY.normalize() < .001f)
                axisY = aimDir;

            // During hold, align the weapon's flat normal (+Z) directly with the open left palm
            // normal so the thin flat rests flush on the palm (cutting edge +X pointing forward-away).
            // During spear windup/throw (or while lowering back from windup), keep holdFlat in the
            // upward hemisphere so a transitioning left hand never flips the crossguard upside down.
            osg::Vec3f upProj = up - holdDir * (holdDir * up);
            if (upProj.normalize() < .001f)
                upProj = up;

            osg::Vec3f holdFlat = lNormal;
            holdFlat -= holdDir * (holdDir * holdFlat);
            if (holdFlat.normalize() < .001f)
            {
                holdFlat = upProj;
            }
            else
            {
                const float upDot = holdFlat * up;
                if (upDot < 0.35f)
                {
                    const float t = std::clamp((0.35f - upDot) / 0.30f, 0.f, 1.f);
                    const float blend = t * t * (3.f - 2.f * t);
                    osg::Vec3f blended = holdFlat * (1.f - blend) + upProj * blend;
                    holdFlat = blended.normalize() >= .001f ? blended : upProj;
                }
            }
            osg::Vec3f holdEdge = holdDir ^ holdFlat;
            if (holdEdge.normalize() < .001f)
                holdEdge = ahead;
            auto edgeHint = holdEdge * (1.f - overheadWeight) + up * overheadWeight;
            edgeHint -= axisY * (axisY * edgeHint);
            if (edgeHint.normalize() < .001f)
            {
                edgeHint = std::abs(axisY * up) < .9f ? up : screenRight;
                edgeHint -= axisY * (axisY * edgeHint);
                edgeHint.normalize();
            }
            const osg::Vec3f axisZ = edgeHint ^ axisY;
            const osg::Matrixf worldFrame(
                edgeHint.x(), edgeHint.y(), edgeHint.z(), 0.f,
                axisY.x(), axisY.y(), axisY.z(), 0.f,
                axisZ.x(), axisZ.y(), axisZ.z(), 0.f,
                0.f, 0.f, 0.f, 1.f);
            const osg::Matrixf localFrameT(
                grip.weaponEdge.x(), grip.weaponAxis.x(), grip.weaponFlat.x(), 0.f,
                grip.weaponEdge.y(), grip.weaponAxis.y(), grip.weaponFlat.y(), 0.f,
                grip.weaponEdge.z(), grip.weaponAxis.z(), grip.weaponFlat.z(), 0.f,
                0.f, 0.f, 0.f, 1.f);
            rotation = (localFrameT * worldFrame).getRotate();
            // Account for any slight local X/Z offset between handle and support slice on asymmetric meshes.
            const osg::Vec3f modelSpan = grip.weaponSupport - grip.weaponHandle;
            if (modelSpan.length2() > 1.f)
            {
                osg::Vec3f modelAxis = modelSpan;
                modelAxis.normalize();
                if (std::abs(modelAxis * grip.weaponAxis) < .999f)
                {
                    osg::Quat fine;
                    fine.makeRotate(rotation * modelAxis, axisY);
                    rotation *= fine;
                }
            }
            position = rightAnchor - rotation * grip.weaponHandle;
        };

        if (grip.meleeWeapon)
        {
            // Model-driven two-handed binding (like shieldStraps):
            // 1) Measure the right-hand grip anchor and left-hand blade/shaft support span
            //    from the weapon's actual geometry.
            // 2) Turn the right palm squarely around the handle axis and seat the left palm
            //    flat under the blade/shaft at the measured separation.
            const auto rNormal = direction(palms[0].normal, original[0]);
            const auto lNormal = direction(palms[1].normal, original[1]);
            const auto rAnchor = palms[0].center * original[0] + rNormal * (grip.weaponHandleRadius + .55f);
            const auto lContact = palms[1].center * original[1]
                + lNormal * (2.15f + grip.weaponSupportThickness + .25f)
                + direction(palms[1].forward, original[1]) * .35f;
            const osg::Vec3f rToL = lContact - rAnchor;
            const float mocapDist = rToL.length();
            const float modelSpan = std::max(7.f, (grip.weaponSupport - grip.weaponHandle).length());
            osg::Vec3f shaftDir = mocapDist > .5f ? (rToL / mocapDist) : -screenRight;
            if (mocapDist > .5f && std::abs(mocapDist - modelSpan) > 1.f && holdWeight > 0.f)
            {
                const float clampedSpan = std::clamp(modelSpan, 10.f, 34.f);
                const osg::Vec3f shift = shaftDir * ((clampedSpan - mocapDist) * holdWeight);
                goals[1].setTrans(goals[1].getTrans() + shift);
            }
            // Align the right fist's grip axis squarely along the weapon handle/aim axis
            // while keeping its authored palm-facing direction.
            auto aimDir = ahead + up * (throwing ? .04f : .22f);
            aimDir.normalize();
            osg::Quat swing, partial;
            swing.makeRotate(shaftDir, aimDir);
            partial.slerp(overheadWeight, osg::Quat(), swing);
            osg::Vec3f rightAxis = partial * shaftDir;
            if (rightAxis.normalize() < .001f)
                rightAxis = shaftDir;
            goals[0] = turnPalmAroundHandle(original[0], palms[0], rightAxis, rNormal, ahead);
            const auto rAlignedNormal = direction(palms[0].normal, goals[0]);
            goals[0].setTrans(rAnchor - rAlignedNormal * (grip.weaponHandleRadius + .55f)
                - osg::Matrixf::transform3x3(palms[0].center, goals[0]));

            poseMeleeWeapon(goals);
            center = (rAnchor + lContact) * .5f;
            depth = ahead;
            lateral = rAnchor - lContact;
            if (lateral.normalize() < .001f)
                lateral = screenRight;
        }
        else if (grip.dual)
        {
            const auto right = palms[0].center * original[0], left = palms[1].center * original[1];
            lateral = right - left;
            if (lateral.normalize() < .001f)
                lateral = screenRight;
            if (grip.shaft)
            {
                osg::Vec3f carryAxis;
                if (uprightPole)
                {
                    // Keep tall floor candelabra, lamp stands, brooms, and shovels upright in
                    // world space even when pitching down, instead of tilting across the screen.
                    const osg::Vec3f worldUp(0.f, 0.f, 1.f);
                    osg::Vec3f horizAhead(ahead.x(), ahead.y(), 0.f);
                    if (horizAhead.normalize() < .05f)
                    {
                        horizAhead = screenRight ^ worldUp;
                        horizAhead.normalize();
                    }
                    carryAxis = worldUp * .96f + screenRight * .18f + horizAhead * .10f;
                    carryAxis.normalize();
                }
                else if (grip.isCrossbow)
                {
                    carryAxis = screenRight * .96f + up * .08f + ahead * .22f;
                    carryAxis.normalize();
                }
                else
                {
                    carryAxis = screenRight + up * .26f + ahead * .16f;
                }
                lateral += (carryAxis - lateral) * ((uprightPole ? .94f : .82f) * holdWeight);
                lateral.normalize();
            }
            depth = ahead;
            if (uprightPole)
            {
                osg::Vec3f horizAhead(ahead.x(), ahead.y(), 0.f);
                if (horizAhead.normalize() >= .05f)
                    depth = horizAhead;
            }
            else if (grip.isCrossbow)
            {
                // Keep flat crossbow limbs right-side-up and horizontal on both upturned open palms.
                depth = osg::Vec3f(0.f, 0.f, 1.f);
            }
            if (overheadTilt && overheadWeight > 0.f)
            {
                const float tilt = overheadWeight * float(osg::PI_2);
                depth = ahead * std::cos(tilt) + up * std::sin(tilt);
            }
            if (std::abs(lateral * depth) > .94f)
                depth = std::abs(lateral * up) > .94f ? ahead : up;
            if (grip.shieldStraps)
                depth -= up * (.72f * holdWeight);
            rotation = alignObject(grip, grip.isCrossbow ? -lateral : lateral * shaftSign, depth);
            const int widthAxis = 3 - grip.lengthAxis - grip.depthAxis;
            center = (right + left) * .5f;
            if (broad)
            {
                // Place the *palms* in view, allowing the bulk to extend away
                // from the player. Keep the sight line above the near rim.
                const float rim = grip.center.z() + grip.half.z() - grip.contact.z();
                // Pull wide loads in until both palms can actually straddle
                // the corners without opening the proximal finger joints backwards.
                // Wide baskets must clear eye level while keeping the outer handles/hands in view.
                const float reach = grip.isBasket ? 40.f
                    : std::clamp(39.f - (grip.span - 26.f) * .75f, 30.f, 39.f);
                const float drop = grip.isBasket ? std::clamp(rim + 9.f, 19.f, 29.f)
                    : std::clamp(rim + 3.f, 9.f, bottom ? 24.f : 20.f);
                const auto carry = ahead * (grip.isBasket ? reach : (wide ? reach : sides ? 34.f : 35.f))
                    - up * drop;
                center += (carry - center) * holdWeight;
            }
            else if (uprightPole)
            {
                osg::Vec3f horizAhead(ahead.x(), ahead.y(), 0.f);
                if (horizAhead.normalize() < .05f)
                    horizAhead = ahead;
                const float pitchDown = std::clamp(-ahead.z(), 0.f, 1.f);
                const osg::Vec3f standCarry = horizAhead * (27.f + 5.f * pitchDown)
                    + screenRight * 4.0f + osg::Vec3f(0.f, 0.f, -12.f + 3.f * pitchDown);
                center += (standCarry - center) * holdWeight;
            }
            else if (grip.uprightShaft)
                center += (ahead * 12.f + screenRight * 2.5f - up * 1.8f) * holdWeight;
            else
            {
                center += (ahead * 12.f - up * (grip.shaft ? 4.f : 7.f + grip.half[widthAxis] * .24f)) * holdWeight;
                if (grip.shaft)
                    center -= screenRight * (3.7f * holdWeight);
            }
            if (overheadTilt && raiseWeight > 0.f && !throwing)
                center += ahead * (6.f * std::sin(float(osg::PI) * raiseWeight));
            position = center + depth * (shaftOffset + shieldOffset + overheadSupport) - rotation * pivot;
        }
        else
        {
            const float soloUp = grip.narrowEnd ? 1.f : -8.f;
            goals[0].setTrans(original[0].getTrans()
                + (ahead * 15.f + screenRight * 10.f + up * soloUp) * holdWeight);
            if (grip.surface && holdWeight > 0.f)
            {
                const auto wrist = goals[0].getTrans();
                if (!grip.narrowEnd || stem)
                {
                    const auto forward = ahead * .8f - screenRight * .6f;
                    const auto facing = stem ? (up ^ forward) : up;
                    auto axis = forward ^ facing;
                    if (neck)
                    {
                        // Tilt the whole fist away from the face. Keep the
                        // neck and all fingers in the same frame.
                        axis += ahead * .31f + screenRight * .14f;
                        axis.normalize();
                    }
                    const auto turned = turnPalmAroundHandle(original[0], palms[0], axis, facing, forward);
                    osg::Quat roll;
                    roll.slerp(holdWeight, original[0].getRotate(), turned.getRotate());
                    goals[0].makeRotate(roll);
                    const bool foot = stem && grip.contact.z() < grip.center.z();
                    const float height = neck ? -7.5f : foot ? -4.f : stem ? 0.f : 3.5f;
                    goals[0].setTrans(wrist + (up * height + screenRight * 2.5f) * holdWeight);
                }
            }
            else if (!grip.narrowEnd && holdWeight > 0.f)
            {
                const auto normal = direction(palms[0].normal, original[0]);
                osg::Quat towardUp, turn;
                towardUp.makeRotate(normal, up);
                turn.slerp(.65f * holdWeight, osg::Quat(), towardUp);
                const osg::Vec3f wrist = goals[0].getTrans();
                goals[0] = original[0] * osg::Matrixf::rotate(turn);
                goals[0].setTrans(wrist);
            }
            soloPose(goals[0]);
        }

        if (stowing)
        {
            const osg::Vec3f tuck = grip.meleeWeapon
                ? (screenRight * 4.f - ahead * 24.f - up * 38.f) * stowWeight
                : (grip.dual ? (-ahead * 24.f - up * 40.f) * stowWeight
                             : (screenRight * 5.f - ahead * 20.f - up * 36.f) * stowWeight);
            position += tuck;
            center += tuck;
            for (unsigned i = 0; i < (grip.dual ? 2u : 1u); ++i)
                goals[i].setTrans(goals[i].getTrans() + tuck);
        }

        bool nearFloor = false;
        if (!picking && !throwing && !stowing)
        {
            // Measure room for the natural grip, before lowering it. This keeps
            // avoidance tied to approaching/leaving scenery instead of fading
            // a stationary pose only after every placement has failed.
            const auto naturalCenter = position + rotation * grip.center;
            const auto aheadAtEyeHeight = position + up * (-naturalCenter * up);
            const auto probeTarget = aheadAtEyeHeight + (position - aheadAtEyeHeight) * raiseWeight;
            const float fraction = sweep(eye - rotation * grip.center, probeTarget + eye, rotation, nullptr);
            const float obstruction = broad ? std::clamp((.55f - fraction) / .45f, 0.f, 1.f)
                                            : std::clamp((1.f - fraction) / .65f, 0.f, 1.f);
            mHeldGripVisibilityTarget = 1.f - obstruction;
            mHeldGripHidden = obstruction >= .999f;
            if ((broad || grip.uprightLight) && raiseWeight == 0.f)
            {
                const auto adjust = stepOffset(grip, eye + position, rotation, ahead,
                    mPtr.getRefData().getPosition().pos[2], sweep);
                if (adjust)
                {
                    nearFloor = true;
                    center += *adjust;
                    position += *adjust;
                }
            }
            if (!nearFloor)
            {
                const auto lower = up
                    * (((broad || grip.uprightLight) ? 14.f : 52.f) * (1.f - getHeldGripOpacity()) * (1.f - raiseWeight));
                position -= lower;
                center -= lower;
                for (unsigned i = 0; i < (grip.dual ? 2u : 1u); ++i)
                    goals[i].setTrans(goals[i].getTrans() - lower);
            }
        }

        osg::Vec3f avoidanceOffset;
        const auto retreat = [&] {
            const auto offset = rotation * grip.center;
            const auto from = avoidanceOffset - offset;
            osg::Vec3f normal;
            const float fraction = sweep(from + eye, position + eye, rotation, &normal);
            const auto delta = from - position;
            // A leg grazing a slope only needs clearance along the surface
            // normal. Retracting the entire grip toward the eye can bring
            // another leg down onto the next step. The final hull check also
            // covers sharp edges and other surfaces along the new path.
            if (nearFloor && fraction < 1.f && normal.z() > .82f)
                return normal * (std::max(0.f, delta * normal) * (1.f - fraction) + 2.8f);
            const float margin = broad ? 2.8f : .65f;
            auto step = delta * std::min(1.f, 1.f - fraction + (fraction < 1.f ? margin / std::max(delta.length(), 1.f) : 0.f));
            // Pull a large item toward the chest. Moving the centre of a
            // tall crate toward the eye would sweep its upper edge over it.
            if (broad && !throwing && raiseWeight < 1.f)
            {
                const float amount = std::clamp((-step * ahead - 5.f) / 28.f, 0.f, 1.f);
                step -= up * std::max(0.f, step * up) * holdWeight;
                // Keep the elbows bent as a rim comes close to the chest.
                // Lifting the wrists into the shoulders flips the forearms
                // and makes the item pivot sharply about the near hand.
                if (!bottom && (!sides || seat))
                {
                    // A seat held at both ends needs to clear the elbows
                    // before the hands can tuck all the way to the chest.
                    const float drop = seat && !nearFloor ? 25.f : 19.f;
                    step -= up * (amount * drop * holdWeight);
                }
            }
            return step;
        };
        // Reach towards the prop's actual contact point before pulling it in.
        // The arm solver limits extension for props near the edge of pickup range.
        const osg::Vec3f startingContact = picking ? pivot * pickupTransform - eye : osg::Vec3f();
        osg::Vec3f reachOffset;
        if (reachWeight > 0.f)
        {
            reachOffset = startingContact - (position + rotation * pivot);
            if (const float distance = reachOffset.length(); distance > 38.f)
                reachOffset *= 38.f / distance;
            reachOffset *= reachWeight;
            position += reachOffset;
        }
        const unsigned count = grip.dual ? 2 : 1;
        std::array<GripArm, 2> arms;
        std::array<osg::Matrixf, 2> hands;
        GripClearance heldClearance;
        const auto desiredPosition = position;
        const auto desiredRotation = rotation;
        const auto desiredCenter = center;
        const auto desiredDepth = depth;
        const auto desiredGoals = goals;
        const auto cameraClear = [&](osg::Vec3f* separation) {
            // Keep the eye outside the prop's oriented render envelope. A
            // world-axis AABB grows as the player turns and can falsely reject
            // an unchanged grip, forcing a sudden switch to another pose.
            // Tall stemmed lights use a compound base+stem+crown hull tested in
            // clear(); check only the stem width here so wide tripod feet and
            // upper candle arms do not falsely reject the carry pose at eye height.
            const bool stemmedLight = uprightPole;
            const osg::Vec3f boxCenter = stemmedLight
                ? osg::Vec3f(grip.contact.x(), grip.contact.y(), grip.center.z())
                : grip.center;
            const osg::Vec3f boxHalf = stemmedLight
                ? osg::Vec3f(std::min(grip.half.x(), grip.thickness + 1.5f),
                      std::min(grip.half.y(), grip.thickness + 1.5f), grip.half.z())
                : grip.half;
            const auto delta = rotation.inverse() * -position - boxCenter;
            osg::Vec3f outside;
            for (unsigned axis = 0; axis < 3; ++axis)
                outside[axis] = delta[axis] - std::clamp(delta[axis], -boxHalf[axis], boxHalf[axis]);
            if (outside.length2() >= 36.f)
                return true;
            if (separation)
            {
                const float distance = outside.normalize();
                *separation = rotation * outside * (distance - 6.f);
            }
            return false;
        };
        const double elapsed = realDuration >= 0.f ? realDuration
                                                   : (frameStamp.getSimulationTime() - mHeldGripSimulationTime);
        const bool history = !picking && mHeldGripSimulationTime >= 0. && elapsed >= 0. && elapsed <= .15
            && !mHeldGripDisplayPose.empty() && pickupTransform == mHeldGripPickupTransform;
        osg::Vec3f fittedRetreat;
        bool solvable = true;
        const auto fitGoals = [&](osg::Vec3f* separation = nullptr) {
            std::array<osg::Matrixf, 2> corrections;
            hands = goals;
            GripArmLimits limits;
            limits.origin = eye;
            limits.minElbowBend = .16f + holdWeight * (wide ? .08f : .36f);
            limits.clavicleTurn = wide ? .36f : 0.f;
            limits.maxElbowBend = 2.55f;
            limits.elbows[0] = { screenRight * .55f - up, .28f * holdWeight };
            limits.elbows[1] = { screenRight * -.55f - up, .28f * holdWeight };
            std::array<osg::Vec3f, 2> contact;
            for (unsigned i = 0; i < count; ++i)
                contact[i] = palms[i].center * goals[i];
            float clamped = 0.f;
            for (unsigned pass = 0; pass < 3; ++pass)
            {
                for (unsigned i = 0; i < count; ++i)
                {
                    const auto wrist = contact[i] - osg::Matrixf::transform3x3(palms[i].center, hands[i]);
                    corrections[i] = osg::Matrixf::translate(wrist - osg::Vec3f(original[i].getTrans()));
                }
                bool degenerateGoal = false;
                if (!solveGripArms(nodes, osg::Matrixf(), [](osg::MatrixTransform* bone) { return bone->getMatrix(); },
                        arms, clamped, limits, &corrections, count, &degenerateGoal))
                {
                    // A wrist coinciding with its shoulder invalidates only this
                    // candidate. Missing or malformed bones invalidate the rig.
                    solvable = degenerateGoal;
                    return false;
                }
                for (unsigned i = 0; i < count; ++i)
                {
                    auto& arm = arms[i];
                    osg::Matrixf forearm = arm.result[1] * arm.result[0] * arm.parent;
                    if (broad || (grip.surface && !grip.dual))
                        forearm = rollForearm(arm, forearm, palms[i], goals[i]);
                    const osg::Matrixf authoredHand = arm.source[2] * forearm;
                    auto desired = goals[i];
                    desired.setTrans(authoredHand.getTrans());
                    hands[i] = grip.meleeWeapon
                        ? (i == 0 ? limitGripWrist(desired, forearm, authoredHand, palms[i], true) : authoredHand)
                        : (grip.uprightShaft ? fitPalmToUprightShaft(authoredHand, forearm, palms[i], lateral)
                                             : limitGripWrist(desired, forearm, authoredHand, palms[i], grip.shieldStraps));
                    arm.result[2] = hands[i] * osg::Matrixf::inverse(forearm);
                    arm.result[2].setTrans(arm.source[2].getTrans());
                }
                if (pass == 1)
                {
                    if (broad && grip.dual && (!sides || seat) && !bottom && !picking && !stowing && !throwing)
                    {
                        // When one elbow reaches its limit, move the other
                        // palm with it instead of twisting the entire rim.
                        const auto right = palms[0].center * hands[0] - contact[0];
                        const auto left = palms[1].center * hands[1] - contact[1];
                        if ((right - left).length2() < 1.f)
                            break;
                        const auto shift = right.length2() > left.length2() ? right : left;
                        for (auto& target : contact)
                            target += shift;
                        continue;
                    }
                    if (!sides || corner || picking || stowing || throwing)
                        break;
                    // A long reach can narrow the solved span by more than
                    // the thickness of a finger. Bring the load closer before
                    // committing the wrists, preserving both points of contact.
                    const float requested = (contact[0] - contact[1]).length();
                    const auto right = palms[0].center * hands[0];
                    const auto left = palms[1].center * hands[1];
                    const float missing = requested - (right - left).length();
                    if (missing <= .02f)
                        break;
                    const float pull = std::min(3.5f, 1.35f * missing) * holdWeight;
                    for (auto& target : contact)
                        target -= ahead * pull;
                }
            }

            std::array<osg::Vec3f, 2> solved;
            for (unsigned i = 0; i < count; ++i)
            {
                hands[i] = arms[i].result[2] * arms[i].result[1] * arms[i].result[0] * arms[i].parent;
                solved[i] = palms[i].center * hands[i];
            }

            heldClearance = {};
            if (grip.meleeWeapon)
                poseMeleeWeapon(hands);
            else if (grip.dual)
            {
                auto anchors = solved;
                if (grip.shaft)
                {
                    const auto right = direction(palms[0].normal, hands[0]);
                    const auto left = direction(palms[1].normal, hands[1]);
                    anchors[0] += right * shaftOffset;
                    // Both fists wrap snugly around the shaft without floating the left palm below it.
                    anchors[1] += left * shaftOffset;
                    if ((right + left).length2() > .01f && !uprightPole && !grip.isCrossbow
                        && !(grip.depthAxis == 2 && !grip.uprightShaft))
                        depth = right + left;
                }
                if (grip.shieldStraps)
                    for (unsigned i = 0; i < 2; ++i)
                        anchors[i] += direction(palms[i].normal, hands[i]) * (strapRadius[i] + .65f);
                osg::Vec3f midpoint = (anchors[0] + anchors[1]) * .5f;
                auto span = anchors[0] - anchors[1];
                if (span.normalize() > .001f)
                {
                    if (grip.shieldStraps)
                    {
                        auto modelSpan = grip.shieldGrips[0] - grip.shieldGrips[1];
                        modelSpan.normalize();
                        osg::Quat align;
                        align.makeRotate(rotation * modelSpan, span);
                        rotation *= align;
                    }
                    else
                    {
                        if ((span ^ depth).length2() < .01f)
                            depth = std::abs(span * up) < .9f ? up : ahead;
                        rotation = alignObject(grip, grip.isCrossbow ? -span : span * shaftSign, depth);
                    }
                }
                else
                    span = lateral;
                if (grip.shield && !grip.shieldStraps)
                {
                    osg::Vec3f normal;
                    normal[grip.depthAxis] = 1.f;
                    depth = rotation * normal;
                    midpoint += depth * shieldOffset;
                    heldClearance = { midpoint - depth * grip.shieldDepth, depth, 0.f, true };
                }
                else if (overheadSupport > 0.f)
                {
                    osg::Vec3f normal;
                    normal[grip.depthAxis] = 1.f;
                    midpoint += (rotation * normal) * overheadSupport;
                }
                if (sides)
                {
                    // Brace the thumb against the near face. The four fingers
                    // reach forward from the knuckles along the side wall.
                    const float setback = corner ? cornerDepth + 1.30f : 0.f;
                    const float offset = .5f * (grip.surface->pads[0].standOff - grip.surface->pads[1].standOff);
                    position = midpoint - rotation * (pivot + osg::Vec3f(offset, -setback, 0));
                }
                else if (broad)
                {
                    // Solving the arms can narrow the span, especially while
                    // lifting. Reproject at that actual separation, then place
                    // the visible object against both pads, in the same frame.
                    const float half = (solved[0] - solved[1]).length() * .5f;
                    const auto a = grip.surface->at(pivot.x() + half);
                    const auto b = grip.surface->at(pivot.x() - half);
                    auto local = a.point - b.point;
                    if (local.normalize() > .001f)
                    {
                        osg::Quat align;
                        align.makeRotate(rotation * local, span);
                        rotation *= align;
                    }
                    position = midpoint - rotation * ((a.point + b.point) * .5f + padOffset(a));
                }
                else
                    position = midpoint - rotation * pivot;
                if (grip.shaft)
                    heldClearance = { midpoint, span,
                        grip.thickness + (grip.uprightLight ? .22f : .18f), false };
            }
            else
                soloPose(hands[0]);
            if (grip.surface && !grip.shaft)
            {
                // Check the bases of all the fingers after wrist limits and
                // elbow extension are applied. They cannot move independently
                // of the palm. Adjust along the support normal before curling.
                osg::Vec3f inward;
                if (broad && !sides)
                    inward.z() = bottom ? 1.f : -1.f;
                else
                    inward[grip.depthAxis] = 1.f;
                const auto inverse = rotation.inverse();
                const auto push = rotation * inward;
                for (int iteration = 0; iteration < 3; ++iteration)
                {
                    float penetration = 0.f;
                    for (unsigned i = 0; i < count; ++i)
                    {
                        const char* prefix = i == 0 ? "Bip01 R Finger" : "Bip01 L Finger";
                        for (int finger = 0; finger <= 4; ++finger)
                        {
                            const auto bone = nodes.find(prefix + std::to_string(finger));
                            if (bone == nodes.end())
                                continue;
                            const auto local = osg::Vec3f(bone->second->getMatrix().getTrans());
                            const auto point = inverse * (local * hands[i] - position);
                            penetration = std::max(penetration, .91f - grip.surface->clearance(point));
                        }
                    }
                    if (penetration < .01f)
                        break;
                    const float maxPush = (broad && !sides && !bottom && !seat) ? .55f : 1.65f;
                    position += push * std::min(penetration, maxPush);
                    if (broad && !sides && !bottom && !seat)
                        break;
                }
            }
            if (broad && !nearFloor && !throwing && !picking && !stowing && raiseWeight < .1f)
            {
                const auto near = position + rotation * pivot;
                if ((near * ahead < 12.f && near * up > -12.f) || (!bottom && near * up > -2.f && grip.half.z() > 13.f))
                    return false;
            }
            return picking || stowing || (cameraClear(separation) && clear(position + eye, rotation, separation));
        };
        // Evaluate candidates without changing the displayed skeleton. The
        // collision predicate applies to the final, joint-limited hand pose.
        const auto evaluate = [&](const osg::Vec3f& offset) {
            avoidanceOffset = screenRight * offset.x() + ahead * offset.y() + up * offset.z();
            position = desiredPosition + avoidanceOffset;
            rotation = desiredRotation;
            center = desiredCenter + avoidanceOffset;
            depth = desiredDepth;
            goals = desiredGoals;
            for (unsigned i = 0; i < count; ++i)
                goals[i].setTrans(goals[i].getTrans() + avoidanceOffset);
            auto wallCorrection = stowing ? osg::Vec3f() : retreat();
            fittedRetreat = wallCorrection;
            const auto correction = reachOffset + wallCorrection;
            position += wallCorrection;
            if (grip.meleeWeapon)
            {
                for (unsigned i = 0; i < 2; ++i)
                    goals[i].setTrans(goals[i].getTrans() + correction);
            }
            else if (grip.dual)
            {
                center += correction;
                for (unsigned i = 0; i < 2; ++i)
                {
                    const auto out = lateral * (i == 0 ? 1.f : -1.f);
                    osg::Vec3f point = center + out * dualSpan;
                    if (grip.shieldStraps)
                    {
                        const auto bar = rotation * osg::Vec3f(0, 1, 0);
                        goals[i] = turnPalmAroundHandle(original[i], palms[i], bar, depth * .62f - out, ahead);
                        point = center + rotation * (grip.shieldGrips[i] - shieldCenter)
                            - direction(palms[i].normal, goals[i]) * (strapRadius[i] + .65f);
                    }
                    else if (grip.shaft)
                    {
                        auto across = up;
                        if (grip.uprightShaft)
                        {
                            across = lateral ^ ahead;
                            if (across.normalize() < .001f)
                                across = up;
                        }
                        const auto support = uprightPole
                            ? (ahead * .85f + (i == 0 ? -across * .3f : across * .25f))
                            : (ahead * .85f - across * .25f);
                        goals[i] = turnPalmAroundHandle(original[i], palms[i], lateral, support, ahead);
                    }
                    else
                    {
                        osg::Quat align, turn;
                        auto support = grip.shield
                            ? (ahead * (1.f - overheadWeight) - out * (.55f + .45f * overheadWeight))
                            : grip.isCrossbow
                                ? up
                                : -out;
                        if (broad)
                        {
                            auto pad = grip.surface->pads[i];
                            if (!sides && !bottom && grip.half.z() > 12.f && holdWeight > 0.f)
                            {
                                const float along = center * ahead;
                                // Keep both hands on their part of the rim as the elbows fold.
                                const float width = std::clamp(along * .49f, dualSpan * .85f, dualSpan);
                                const float reach = dualSpan + (width - dualSpan) * holdWeight;
                                pad = grip.surface->at(pivot.x() + (i == 0 ? reach : -reach));
                            }
                            const auto forward = rotation * osg::Vec3f(0, 1, seat ? -.25f : (!sides && !bottom ? -.38f : 0.f));
                            support = sides ? -out : rotation * osg::Vec3f(0, 0, bottom ? 1.f : -1.f);
                            if (sides)
                            {
                                auto normal = pad.inward;
                                normal.z() = 0.f;
                                support = rotation * normal;
                                support.normalize();
                            }
                            point = center + rotation * (pad.point + padOffset(pad) - pivot);
                            auto across = forward ^ support;
                            across.normalize();
                            goals[i] = turnPalmAroundHandle(original[i], palms[i], across, support, forward);
                        }
                        else
                        {
                            support.normalize();
                            align.makeRotate(direction(palms[i].normal, original[i]), support);
                            turn.slerp(.85f, osg::Quat(), align);
                            goals[i] = original[i] * osg::Matrixf::rotate(turn);
                        }
                    }
                    goals[i].setTrans(point
                        - osg::Matrixf::transform3x3(palms[i].center, goals[i]));
                }
            }
            else
                goals[0].setTrans(goals[0].getTrans() + correction);

            return fitGoals();
        };
        // Refine a collision boundary instead of displaying the coarse search
        // samples. Always reevaluate the accepted side so hands and item share
        // one tested pose; interpolating their final transforms could clip.
        const auto refine = [&](osg::Vec3f blocked, osg::Vec3f safe) {
            for (unsigned step = 0; step < 8 && solvable; ++step)
            {
                const auto midpoint = (blocked + safe) * .5f;
                if (evaluate(midpoint))
                    safe = midpoint;
                else
                    blocked = midpoint;
            }
            return evaluate(safe);
        };
        bool placed = false;
        osg::Vec3f previous;
        if (history)
        {
            previous = mHeldGripPose.offset;
            if (evaluate(previous))
            {
                // Release the avoidance gradually as room opens up. Its view
                // space history follows the player while walking and looking.
                auto goal = previous * float(std::exp(-8. * elapsed));
                if (goal.length2() < .0001f)
                    goal = {};
                placed = evaluate(goal) || refine(goal, previous);
            }
        }
        if (!placed && solvable)
        {
            osg::Vec3f blocked = history ? previous : osg::Vec3f();
            placed = evaluate(blocked);
            if (!placed && history && evaluate(osg::Vec3f()))
                placed = refine(previous, osg::Vec3f());
            if (!placed && solvable && overheadWeight > .25f)
            {
                // While raising or throwing overhead, clear the head/ceiling by
                // shifting forward and upward instead of plunging into the body
                // or teleporting sideways across the view.
                const std::array<osg::Vec3f, 16> overheadCandidates{
                    osg::Vec3f(0.f, 6.f, 0.f), osg::Vec3f(0.f, 12.f, 0.f), osg::Vec3f(0.f, 18.f, 0.f),
                    osg::Vec3f(0.f, 4.f, 6.f), osg::Vec3f(0.f, 10.f, 8.f), osg::Vec3f(0.f, 16.f, 10.f),
                    osg::Vec3f(0.f, 0.f, 6.f), osg::Vec3f(0.f, 0.f, 12.f), osg::Vec3f(0.f, 0.f, 18.f),
                    osg::Vec3f(0.f, 8.f, -4.f), osg::Vec3f(0.f, 14.f, -6.f), osg::Vec3f(0.f, 20.f, -8.f),
                    osg::Vec3f(0.f, 14.f, -12.f), osg::Vec3f(0.f, 20.f, -14.f),
                    osg::Vec3f(0.f, -6.f, 6.f), osg::Vec3f(0.f, -6.f, 12.f)
                };
                for (const auto& candidate : overheadCandidates)
                {
                    if (!solvable)
                        break;
                    if (evaluate(candidate))
                    {
                        placed = refine(osg::Vec3f(), candidate);
                        break;
                    }
                }
            }
            else if (!placed && solvable)
            {
                // When a large box is near the floor, lowering it increases
                // penetration. Try lifting it and keeping the rim in reach.
                // Against a wall, raising a tucked seat past the shoulders
                // would reverse the retraction for just one frame.
                if ((broad || uprightPole) && (!seat || nearFloor))
                {
                    for (float height : { 4.f, 8.f, 14.f, 22.f, 32.f, 42.f })
                    {
                        const osg::Vec3f higher(0.f, 0.f, height);
                        if (evaluate(higher))
                        {
                            placed = refine(osg::Vec3f(), higher);
                            break;
                        }
                    }
                }
                const osg::Vec3f base = history ? previous : osg::Vec3f();
                osg::Vec3f downBlocked = base;
                for (unsigned attempt = 1; !placed && solvable && attempt <= 16; ++attempt)
                {
                    osg::Vec3f candidate = base;
                    candidate.z() = std::max(-64.f, candidate.z() - float(attempt * 4));
                    if (candidate == downBlocked)
                        break;
                    if (evaluate(candidate))
                        placed = refine(downBlocked, candidate);
                    else
                        downBlocked = candidate;
                }
                // Keep two-handed side avoidance modest so turning near scenery does
                // not pull the far arm across the screen or ping-pong sides.
                const unsigned sideSteps = grip.dual ? 2u : 4u;
                const float firstSide = (history && previous.x() < -.5f) ? -1.f : 1.f;
                for (float side : { firstSide, -firstSide })
                    for (unsigned row = 0; !placed && solvable && row < 2; ++row)
                    {
                        const float z = -12.f - 12.f * float(row);
                        osg::Vec3f sideBlocked(0.f, 0.f, z);
                        for (unsigned col = 0; !placed && solvable && col < sideSteps; ++col)
                        {
                            const osg::Vec3f candidate(side * (12.f + 8.f * float(col)), 0.f, z);
                            if (evaluate(candidate))
                                placed = refine(sideBlocked, candidate);
                            else
                                sideBlocked = candidate;
                        }
                    }
            }
        }
        if (!solvable)
            return HeldGripResult::Waiting;
        if (!placed)
        {
            // Fade the last fitted grip as a whole. Restoring the authored hold
            // here would visibly snap the wrists away from the prop before the
            // opacity reaches zero. Keep the hidden item following the view too.
            if (pickupTransform == mHeldGripPickupTransform && reapplyHeldGripPose(frameStamp))
            {
                position = eye + view * mHeldGripPose.item;
                rotation = mHeldGripViewRotation * view;
            }
            else
            {
                position = pickupTransform.getTrans();
                rotation = pickupTransform.getRotate();
            }
            return HeldGripResult::Occluded;
        }

        if (history && !throwing && elapsed > 0.)
        {
            // Smooth the solved hand goals, not the prop transform. Retraction
            // and collision-search branches can change even after refining an
            // offset. Refit the arms and revalidate the prop at every trial.
            const auto target = hands;
            const auto targetArms = arms;
            const auto targetPosition = position;
            const auto targetRotation = rotation;
            const auto targetDepth = depth;
            const auto targetClearance = heldClearance;
            const auto viewRotation = osg::Matrixf::rotate(view);
            std::array<osg::Matrixf, 2> previousHands;
            float distance = 0.f;
            for (unsigned i = 0; i < count; ++i)
            {
                previousHands[i] = mHeldGripHands[i] * viewRotation;
                distance = std::max(distance,
                    (osg::Vec3f(target[i].getTrans()) - osg::Vec3f(previousHands[i].getTrans())).length());
            }
            const auto blend = [&](float weight, const osg::Vec3f& offset = {}, osg::Vec3f* separation = nullptr) {
                rotation = targetRotation;
                depth = targetDepth;
                for (unsigned i = 0; i < count; ++i)
                {
                    osg::Vec3f prevTrans, targetTrans, prevScale, targetScale;
                    osg::Quat prevRot, targetRot, prevSo, targetSo;
                    previousHands[i].decompose(prevTrans, prevRot, prevScale, prevSo);
                    target[i].decompose(targetTrans, targetRot, targetScale, targetSo);
                    osg::Quat orientation;
                    orientation.slerp(weight, prevRot, targetRot);
                    const osg::Vec3f scale = prevScale * (1.f - weight) + targetScale * weight;
                    goals[i] = osg::Matrixf::scale(scale) * osg::Matrixf::rotate(orientation);
                    goals[i].setTrans(prevTrans * (1.f - weight) + targetTrans * weight + offset);
                }
                return fitGoals(separation);
            };
            // Tuck down as the seat is pushed back. If the hands lag
            // behind the advancing wall, the last bit of elbow clearance
            // can otherwise require the entire downward motion at once.
            const bool tucking = seat && !nearFloor
                && -fittedRetreat * ahead > std::max(2.f, 1.f - mHeldGripPose.retreat.y());
            const float maxSpeed = tucking ? 350.f : (raiseWeight > 0.f || stowing) ? 320.f : 90.f;
            const float weight = std::min(float(1. - std::exp((tucking ? -50. : -16.) * elapsed)),
                float(maxSpeed * elapsed) / std::max(distance, .001f));
            const auto followContact = [&] {
                osg::Vec3f separation;
                if (blend(weight, {}, broad ? &separation : nullptr))
                    return true;

                // A post can separate two valid poses. Sliding both hands
                // along its face keeps us on the current side. Searching
                // only the segment to the target can jump across the post.
                // Bound the correction so a deep overlap still follows
                // the validated retraction below.
                constexpr float maxSlide = 8.f;
                osg::Vec3f offset;
                for (unsigned attempt = 0; attempt < 5 && separation.length2() > 0.f; ++attempt)
                {
                    const float length = separation.normalize();
                    offset += separation * (length + .5f);
                    if (offset.length2() > maxSlide * maxSlide)
                        break;
                    separation = {};
                    if (blend(weight, offset, &separation))
                        return true;
                }
                return false;
            };
            if (!followContact())
            {
                // Walking into an obstacle can require faster correction.
                // Keep the nearest tested safe blend instead of easing through
                // a wall. The full target was already found to fit above.
                float blocked = weight, safe = 1.f;
                for (unsigned step = 0; step < 8; ++step)
                {
                    const float midpoint = (blocked + safe) * .5f;
                    if (blend(midpoint))
                        safe = midpoint;
                    else
                        blocked = midpoint;
                }
                if (!blend(safe))
                {
                    // Re-solving an already clamped wrist can differ slightly
                    // at a contact boundary. Preserve the validated target if
                    // no intermediate refit survives that numerical change.
                    arms = targetArms;
                    hands = target;
                    position = targetPosition;
                    rotation = targetRotation;
                    heldClearance = targetClearance;
                }
            }
        }

        if (nearFloor)
        {
            // Use the fitted rim height, so visibility follows the hands
            // smoothly even after the leading edge clears a step.
            const float rim = (position + rotation * pivot) * up;
            mHeldGripVisibilityTarget = std::min(mHeldGripVisibilityTarget, std::clamp(.85f - rim / 22.f, .4f, 1.f));
        }
        const auto setPose = [&](osg::MatrixTransform* bone, const osg::Matrixf& pose) {
            mHeldGripSourcePose.emplace_back(bone, bone->getMatrix());
            bone->setMatrix(pose);
        };
        for (unsigned i = 0; i < count; ++i)
        {
            if (arms[i].clavicle)
                setPose(arms[i].clavicle, arms[i].clavicleResult);
            for (unsigned joint = 0; joint < arms[i].bones.size(); ++joint)
                setPose(arms[i].bones[joint], arms[i].result[joint]);
        }

        if (grip.meleeWeapon)
        {
            // Right hand: dynamically wrap fingers and thumb around the measured handle cylinder
            // (same clearance solver as shieldStraps) so every weapon grip fits cleanly.
            const GripClearance handleClearance{
                position + rotation * grip.weaponHandle,
                rotation * grip.weaponAxis,
                grip.weaponHandleRadius + .22f,
                false
            };
            const float rightCurl = std::clamp(1.25f - (grip.weaponHandleRadius / palms[0].width) * .55f, .70f, 1.f);
            curlGripFingers(nodes, "Bip01 R Finger", hands[0], palms[0], rightCurl * graspWeight,
                handleClearance, setPose);
            closeGripThumb(nodes, "Bip01 R Finger", hands[0], palms[0], grip.weaponHandleRadius,
                .82f * graspWeight, handleClearance, setPose);

            // Left hand: keep fingers gently open underneath the blade/shaft support plane
            // so fingers never clip through the blade during hold.
            if (count > 1 && holdWeight > .05f)
            {
                const auto lNormal = direction(palms[1].normal, hands[1]);
                const auto leftBladeUnder = palms[1].center * hands[1]
                    + lNormal * 2.15f + direction(palms[1].forward, hands[1]) * .35f;
                const GripClearance bladePlane{ leftBladeUnder, lNormal, 0.f, true };
                curlGripFingers(nodes, "Bip01 L Finger", hands[1], palms[1], .06f * holdWeight,
                    bladePlane, setPose);
            }
        }
        else
            for (unsigned i = 0; i < count; ++i)
            {
                const auto& hand = hands[i];
                const float relativeThickness = grip.thickness / palms[i].width;
                const float curl = fists ? 1.f
                    : grip.paperSheet    ? 0.f
                    : grip.throwingStar  ? 0.f
                    : grip.pinchGrip     ? 1.f
                    : grip.shield        ? .24f
                    : seat               ? .52f
                    : broad              ? (sides ? .32f : (bottom ? .45f : 1.f))
                    : grip.dual          ? (grip.firmGrip ? .92f : .05f)
                    : wrapsShaft         ? std::clamp(1.37f - relativeThickness * .65f, .60f, 1.f)
                                         : std::clamp(.80f - .20f * relativeThickness, .27f, .64f);
                const char* prefix = i == 0 ? "Bip01 R Finger" : "Bip01 L Finger";
                const bool steady = (grip.surface || grip.shaft || grip.shield || grip.narrowEnd) && history
                    && !mHeldGripPose.picking && holdWeight == 1.f && !stowing;
                // Keep the solved finger chain while its contact patch stays
                // put. In particular a tiny wrist correction must not switch
                // a thumb between two valid sides of the same rim. Compare
                // against the last *fit* so small real changes accumulate.
                if (steady)
                {
                    const auto inverse = rotation.inverse();
                    osg::Matrixf contact = hand * osg::Matrixf::rotate(inverse);
                    contact.setTrans(inverse * (osg::Vec3f(hand.getTrans()) - position));
                    const auto& last = mHeldFingerContacts[i];
                    // Tolerate 0.5 units of drift and ~4.5 degrees of wrist rotation.
                    // On plumb-hanging bail grips (lanterns) and settled shaft grips, lock finger curl
                    // so idle breathing never re-solves across a sharp polygon edge.
                    const bool fixed = last
                        && ((grip.shaft || (grip.uprightLight && bottom))
                            || ((contact.getTrans() - last->getTrans()).length2() < .60f
                                && std::abs(contact.getRotate().asVec4() * last->getRotate().asVec4()) > .9978));
                    if (fixed)
                    {
                        bool restored = false;
                        for (const auto& [node, pose] : mHeldGripDisplayPose)
                            if (node.valid() && Misc::StringUtils::ciStartsWith(node->getName(), prefix))
                            {
                                setPose(node.get(), pose);
                                restored = true;
                            }
                        if (restored)
                            continue;
                    }
                    mHeldFingerContacts[i] = contact;
                }
                else
                    mHeldFingerContacts[i].reset();

                const auto setFinger = [&](osg::MatrixTransform* bone, const osg::Matrixf& pose) {
                    if (!steady)
                        return setPose(bone, pose);
                    const auto it = std::find_if(mHeldGripDisplayPose.begin(), mHeldGripDisplayPose.end(),
                        [bone](const auto& entry) { return entry.first == bone; });
                    if (it == mHeldGripDisplayPose.end())
                        return setPose(bone, pose);
                    const auto from = it->second.getRotate();
                    const auto to = pose.getRotate();
                    const double angle = 2. * std::acos(std::min(1., std::abs(from.asVec4() * to.asVec4())));
                    if (angle <= .012)
                        return setPose(bone, pose);
                    // Keep phalanx lengths fixed while changing contact.
                    // Finish the transition before reusing a solved pose.
                    if (!grip.shaft && !(grip.uprightLight && bottom))
                        mHeldFingerContacts[i].reset();
                    osg::Quat local;
                    local.slerp(std::min(1. - std::exp(-24. * elapsed), 7. * elapsed / angle), from, to);
                    auto blended = osg::Matrixf::rotate(local);
                    blended.setTrans(pose.getTrans());
                    setPose(bone, blended);
                };
                GripClearance clearance = heldClearance;
                const float thickness = grip.shieldStraps ? strapRadius[i] : grip.thickness;
                if (grip.shieldStraps)
                    clearance = { position + rotation * grip.shieldGrips[i], rotation * osg::Vec3f(0, 1, 0),
                        thickness + .38f, false };
                if (broad)
                {
                    const auto pad = sides
                        ? grip.surface->pads[i]
                        : grip.surface->at((rotation.inverse() * (palms[i].center * hand - position)).x());
                    clearance = { position + rotation * pad.point, direction(palms[i].normal, hand), 0.f, true };
                    if (sides || !bottom)
                        clearance.thumb = GripClearance::Thumb::Brace;
                    clearance.corner = corner;
                    osg::Vec3f target;
                    if (seat)
                    {
                        target = pad.point + pad.inward * 3.4f;
                        target.y() += .9f;
                        target.z() = grip.center.z() + grip.half.z() - .35f;
                    }
                    else if (!sides && !bottom)
                    {
                        // Rim/backrest rail: keep thumbs resting along the top/inner edge instead of dangling downward.
                        target = pad.point + osg::Vec3f(i == 0 ? -2.8f : 2.8f, .3f, .45f);
                    }
                    else if (bottom && !grip.scenery && grip.half.z() < 1.5f)
                    {
                        // Thin flat sheets (parchment/notes): rest thumbs flat underneath the sheet (never stab through).
                        target = pad.point + osg::Vec3f(i == 0 ? -2.4f : 2.4f, -1.8f, 0.f);
                        target.z() = grip.center.z() - grip.half.z() - .8f;
                    }
                    else
                        target = pad.point + (cradle ? osg::Vec3f(i == 0 ? 2.15f : -2.15f, 2.8f, 4.65f)
                            : osg::Vec3f(i == 0 ? -3.f : 3.f, bottom ? -3.f : -1.4f, bottom ? .3f : -2.f));
                    clearance.thumbTarget = position + rotation * target;
                }
                if (grip.narrowEnd)
                {
                    osg::Vec3f axis;
                    axis[grip.lengthAxis] = 1.f;
                    clearance = { position + rotation * grip.contact, rotation * axis, grip.thickness + .43f, false };
                    if (neck)
                        clearance.thumb = GripClearance::Thumb::Wrap;
                }
                if (grip.surface && !grip.shaft && !(grip.firmGrip && grip.narrowEnd))
                {
                    clearance.surface = grip.surface.get();
                    clearance.origin = position;
                    clearance.inverse = rotation.inverse();
                }
                const bool isChairRim = broad && !sides && !bottom && !seat && !grip.isBasket;
                const bool isThinAmmo = grip.pinchGrip && !grip.paperSheet && !grip.throwingStar;
                const GripClearance fingerClearance = (isChairRim || seat || isThinAmmo) ? GripClearance{} : clearance;
                const float fingerCurl = isChairRim ? .68f : seat ? .82f : curl;
                curlGripFingers(nodes, prefix, hand, palms[i], fingerCurl * graspWeight, fingerClearance, setFinger);
                if (grip.surface && !wrapsShaft && !broad)
                {
                    clearance.plane = true;
                    clearance.center = position + rotation * grip.contact;
                    clearance.axis = direction(palms[i].normal, hand);
                }
                if (wrapsShaft || grip.shield || grip.surface || grip.paperSheet || grip.throwingStar)
                {
                    float thumbTurn = (fists ? .88f : .65f) * graspWeight;
                    if (grip.pinchGrip)
                    {
                        // Pinch: keep thumb opposing tightly onto the index fingertip.
                        clearance.surface = nullptr;
                        clearance.plane = false;
                        clearance.radius = (grip.paperSheet || grip.throwingStar) ? .18f : .22f;
                        if (grip.paperSheet)
                            clearance.thumbTarget = palms[i].center * hand
                                + direction(palms[i].forward, hand) * .65f
                                + direction(palms[i].normal, hand) * 2.75f;
                        else if (grip.throwingStar)
                            clearance.thumbTarget = palms[i].center * hand
                                + direction(palms[i].forward, hand) * .65f
                                + direction(palms[i].normal, hand) * 2.75f;
                        thumbTurn = (grip.paperSheet || grip.throwingStar ? 1.f : .98f) * graspWeight;
                    }
                    else if (grip.firmGrip && grip.narrowEnd)
                    {
                        if (!clearance.surface && !clearance.plane)
                            clearance.radius = grip.isCrossbow ? grip.thickness * .35f : (grip.thickness + .28f);
                        thumbTurn = .96f * graspWeight;
                    }
                    else if (uprightPole && grip.shaft && !clearance.surface && !clearance.plane)
                    {
                        clearance.radius = grip.thickness + .52f;
                        thumbTurn = .92f * graspWeight;
                    }
                    if (seat)
                    {
                        clearance.surface = nullptr;
                        clearance.plane = false;
                        clearance.thumb = GripClearance::Thumb::Reach;
                        thumbTurn = 1.f * graspWeight;
                    }
                    if (broad && bottom && !grip.scenery && grip.half.z() < 1.5f)
                    {
                        clearance.surface = nullptr;
                        clearance.plane = false;
                        thumbTurn = .95f * graspWeight;
                    }
                    closeGripThumb(nodes, prefix, hand, palms[i], thickness, thumbTurn,
                        clearance, setFinger);
                }
            }
        if (picking)
        {
            // Leave the item on its surface until the reach arrives, then
            // take it smoothly from its resting pose to the fitted hands.
            const auto carriedContact = position + rotation * pivot;
            const auto pickupPoint = startingContact + (carriedContact - startingContact) * pickupWeight;
            const auto carriedRotation = rotation;
            rotation.slerp(pickupWeight, pickupTransform.getRotate(), carriedRotation);
            position = pickupPoint - rotation * pivot;
        }
        updateBounds();
        mHeldGripDisplayPose.clear();
        for (const auto& [bone, source] : mHeldGripSourcePose)
            if (bone.valid() && std::none_of(mHeldGripDisplayPose.begin(), mHeldGripDisplayPose.end(),
                    [&](const auto& entry) { return entry.first == bone; }))
                mHeldGripDisplayPose.emplace_back(bone, bone->getMatrix());
        mHeldGripViewRotation = rotation * view.inverse();
        // Cache the completed fit: a later animation transition may restore the
        // source bones before a Lua audit runs on the following frame.
        const auto worldToView = osg::Matrixf::rotate(view.inverse());
        for (unsigned i = 0; i < count; ++i)
            mHeldGripHands[i] = hands[i] * worldToView;
        mHeldGripSimulationTime = frameStamp.getSimulationTime();
        mHeldGripPickupTransform = pickupTransform;
        const auto inverseView = view.inverse();
        mHeldGripPose = { frameStamp.getFrameNumber(), time, picking,
            inverseView * avoidanceOffset, inverseView * fittedRetreat,
            inverseView * osg::Vec3f(hands[0].getTrans()),
            count > 1 ? inverseView * osg::Vec3f(hands[1].getTrans()) : osg::Vec3f(),
            inverseView * position };
        position += eye;
        return HeldGripResult::Placed;
    }
}
