#include "animation.hpp"

#include <components/esm3/saverecovery.hpp>
#include "corpsebatcher.hpp"
#include "npcweaponpreload.hpp"

#include <components/sceneutil/templateref.hpp>

#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <future>
#include <thread>

#include <algorithm>
#include <limits>
#include <set>
#include <array>

#include <osg/BlendFunc>
#include <osg/Camera>
#include <osgUtil/LineSegmentIntersector>
#include <osgUtil/IntersectionVisitor>
#include <osg/ComputeBoundsVisitor>
#include <osg/FrontFace>
#include <osg/LightModel>
#include <osg/Material>
#include <osg/Matrix>
#include <osg/MatrixTransform>
#include <osg/Switch>

#include <osg/Vec4f>
#include <osgParticle/ParticleProcessor>
#include <osgParticle/ParticleSystem>

#include <osgAnimation/Bone>
#include <osgAnimation/UpdateBone>

#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/debug/debuglog.hpp>

#include <components/resource/animblendrulesmanager.hpp>
#include <components/resource/keyframemanager.hpp>
#include <components/resource/scenemanager.hpp>

#include <components/esm3/loadarmo.hpp>
#include <components/esm3/loadcont.hpp>
#include <components/esm3/loadcrea.hpp>
#include <components/esm3/loadmgef.hpp>
#include <components/esm3/loadnpc.hpp>
#include <components/esm3/loadrace.hpp>
#include <components/esm3/loadweap.hpp>
#include <components/esm3/releasedequipmentstate.hpp>
#include <components/esm4/loadligh.hpp>

#include <components/misc/constants.hpp>
#include <components/misc/pathhelpers.hpp>
#include <components/misc/resourcehelpers.hpp>
#include <components/nifosg/controller.hpp>

#include <components/vfs/manager.hpp>
#include <components/vfs/pathutil.hpp>
#include <components/vfs/recursivedirectoryiterator.hpp>

#include <components/sceneutil/controller.hpp>
#include <components/sceneutil/keyframe.hpp>
#include <components/sceneutil/lightcommon.hpp>
#include <components/sceneutil/lightmanager.hpp>
#include <components/sceneutil/lightutil.hpp>
#include <components/sceneutil/morphgeometry.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/sceneutil/riggeometry.hpp>
#include <components/sceneutil/skeleton.hpp>
#include <components/sceneutil/statesetupdater.hpp>
#include <components/sceneutil/util.hpp>
#include <components/sceneutil/visitor.hpp>

#include <components/settings/values.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/luamanager.hpp"
#include "../mwbase/world.hpp"
#include "../mwworld/cellstore.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/containerstore.hpp"
#include "../mwworld/datetimemanager.hpp"
#include "../mwworld/esmstore.hpp"

#include "../mwmechanics/character.hpp" // FIXME: for MWMechanics::Priority
#include "../mwmechanics/creaturestats.hpp"
#include "../mwmechanics/drawstate.hpp"
#include "../mwmechanics/weapontype.hpp"

#include "actorutil.hpp"
#include "projectilemodel.hpp"
#include "rotatecontroller.hpp"
#include "releasedequipment.hpp"
#include "releasedequipmentcompat.hpp"
#include "util.hpp"
#include "vismask.hpp"

namespace
{
    enum class DaggerThrowAction
    {
        None,
        ThrowIn,
        ThrowHold,
        ThrowOut
    };

    struct DaggerItemCommand
    {
        float mTime;
        bool mReverse;
        bool mFast;
        bool mReset = false;
        DaggerThrowAction mThrowAction = DaggerThrowAction::None;
    };

    // Dark Messiah animates each dagger as a separate entity. Its item clock
    // survives arm clip changes, and a repeated request usually keeps the
    // unfinished item sequence. Store that state on the mount, not on a clip.
    class DaggerItemState : public osg::Object
    {
    public:
        enum class ThrowMode
        {
            None,
            In,
            Out
        };

        DaggerItemState() { setName("BrutalDaggerItemClock"); }
        DaggerItemState(const DaggerItemState& other, const osg::CopyOp& copy)
            : osg::Object(other, copy)
        {
        }
        META_Object(MWRender, DaggerItemState)

        bool mInitialized = false;
        bool mReverse = false;
        bool mFast = false;
        ThrowMode mThrowMode = ThrowMode::None;
        float mElapsed = 1000.f;
        std::shared_ptr<float> mArmTime;
        std::weak_ptr<float> mPendingArmTime;
        float mPendingPhaseStart = 0.f;
        float mClockAtHandoff = 0.f;
        float mLastArmTime = 0.f;
        float mPhaseStart = 0.f;
        float mLoopStart = 0.f;
        float mLoopStop = 0.f;
        std::vector<DaggerItemCommand> mCommands;
        unsigned int mLastFrame = ~0u;
    };

    class DaggerSampleTime : public SceneUtil::ControllerSource
    {
    public:
        float mTime = 0.f;
        float getValue(osg::NodeVisitor*) override { return mTime; }
    };

    class DaggerItemController
        : public SceneUtil::NodeCallback<DaggerItemController, NifOsg::MatrixTransform*>
    {
        struct Primitive
        {
            float mStart = -1.f;
            float mStop = -1.f;
        };
        osg::ref_ptr<SceneUtil::KeyframeController> mTrack;
        osg::ref_ptr<SceneUtil::KeyframeController> mProbe;
        osg::ref_ptr<NifOsg::MatrixTransform> mArmFrame;
        std::shared_ptr<DaggerSampleTime> mProbeTime = std::make_shared<DaggerSampleTime>();
        osg::ref_ptr<DaggerItemState> mState;
        std::shared_ptr<float> mArmTime;
        std::array<Primitive, 4> mPrimitives;
        Primitive mThrowIn;
        Primitive mThrowOut;
        std::vector<DaggerItemCommand> mCommands;
        float mStart;
        float mEntry;
        float mStop;
        float mLoopStart;
        float mLoopStop;
        bool mRight;
        float mThrowShiftScale = 1.f;
        float mAdvancedThisFrame = 0.f;
        float mRangeScale = 1.f;
        float mOldClockAtHandoff = 0.f;

        bool hasThrowPrimitives() const
        {
            return mRight && mThrowIn.mStart >= 0.f && mThrowIn.mStop > mThrowIn.mStart
                && mThrowOut.mStart >= 0.f && mThrowOut.mStop > mThrowOut.mStart;
        }

        static std::size_t primitiveIndex(bool reverse, bool fast)
        {
            return static_cast<std::size_t>(reverse) + 2 * static_cast<std::size_t>(fast);
        }

        void advance(float duration)
        {
            const float elapsed = std::max(0.f, duration) * mRangeScale;
            mAdvancedThisFrame += elapsed;
            mState->mElapsed = std::min(1000.f, mState->mElapsed + elapsed);
        }

        void range(float begin, float end, bool includeBegin, const std::vector<DaggerItemCommand>& commands)
        {
            float cursor = begin;
            for (const DaggerItemCommand& command : commands)
            {
                if (command.mTime < begin || (!includeBegin && command.mTime == begin)
                    || command.mTime > end)
                    continue;
                advance(command.mTime - cursor);
                cursor = command.mTime;
                if (command.mReset)
                {
                    mState->mThrowMode = DaggerItemState::ThrowMode::None;
                    mState->mReverse = mRight;
                    mState->mFast = false;
                    mState->mElapsed = 1000.f;
                    continue;
                }
                if (command.mThrowAction != DaggerThrowAction::None)
                {
                    if (command.mThrowAction == DaggerThrowAction::ThrowIn)
                    {
                        if (mState->mThrowMode != DaggerItemState::ThrowMode::In)
                        {
                            mState->mThrowMode = DaggerItemState::ThrowMode::In;
                            mState->mReverse = true;
                            mState->mFast = false;
                            mState->mElapsed = 0.f;
                        }
                    }
                    else if (command.mThrowAction == DaggerThrowAction::ThrowHold)
                    {
                        if (mState->mThrowMode != DaggerItemState::ThrowMode::In)
                        {
                            mState->mThrowMode = DaggerItemState::ThrowMode::In;
                            mState->mReverse = true;
                            mState->mFast = false;
                            mState->mElapsed = 1000.f;
                        }
                    }
                    else if (command.mThrowAction == DaggerThrowAction::ThrowOut)
                    {
                        if (mState->mThrowMode != DaggerItemState::ThrowMode::Out)
                        {
                            const float prevElapsed = mState->mElapsed;
                            const bool fromIn = mState->mThrowMode == DaggerItemState::ThrowMode::In;
                            mState->mThrowMode = DaggerItemState::ThrowMode::Out;
                            mState->mReverse = true;
                            mState->mFast = false;
                            if (fromIn && hasThrowPrimitives())
                            {
                                const float inDur = mThrowIn.mStop - mThrowIn.mStart;
                                const float outDur = mThrowOut.mStop - mThrowOut.mStart;
                                const float progress = inDur > 1e-4f ? std::clamp(prevElapsed / inDur, 0.f, 1.f) : 1.f;
                                mState->mElapsed = std::max(0.f, outDur) * (1.f - progress);
                            }
                            else
                                mState->mElapsed = 0.f;
                        }
                    }
                    continue;
                }
                const bool wasInThrow = mState->mThrowMode != DaggerItemState::ThrowMode::None;
                mState->mThrowMode = DaggerItemState::ThrowMode::None;
                // Preserve the visible item pose/clock for a repeated grip.
                // The source server sometimes changes the right sequence ID
                // for this request, but actual reference renders do not rewind
                // the blade through the opposite grip. Replaying its raw first
                // pose here would create an extra 180-degree spin.
                if (!wasInThrow && mState->mReverse == command.mReverse)
                    continue;
                mState->mReverse = command.mReverse;
                mState->mFast = command.mFast;
                mState->mElapsed = 0.f;
            }
            advance(end - cursor);
        }

        void timedRange(float begin, float end, bool includeBegin, float budget,
            const std::vector<DaggerItemCommand>& commands)
        {
            const float span = std::max(0.f, end - begin);
            mRangeScale = span > 0.f ? budget / span : 0.f;
            range(begin, end, includeBegin, commands);
            mRangeScale = 1.f;
            if (span == 0.f)
                advance(budget);
        }

    public:
        DaggerItemController(SceneUtil::KeyframeController* track, DaggerItemState* state,
            std::shared_ptr<float> armTime, const SceneUtil::TextKeyMap& keys, std::string_view group,
            float start, float entry, float stop, float loopStart, float loopStop, bool right,
            NifOsg::MatrixTransform* armFrame, float throwShiftScale = 1.f)
            : mTrack(track)
            , mArmFrame(armFrame)
            , mState(state)
            , mArmTime(std::move(armTime))
            , mStart(start)
            , mEntry(std::min(entry, *mArmTime))
            , mStop(stop)
            , mLoopStart(std::clamp(loopStart, start, stop))
            , mLoopStop(std::clamp(loopStop, start, stop))
            , mRight(right)
            , mThrowShiftScale(throwShiftScale)
        {
            if (mState->mArmTime != mArmTime || mState->mPhaseStart != mStart)
            {
                // Capture before a background idle can keep advancing after
                // losing the arms. Rebuilding other controllers before UPDATE
                // must preserve this first handoff snapshot.
                if (mState->mPendingArmTime.lock() != mArmTime || mState->mPendingPhaseStart != mStart)
                {
                    mState->mPendingArmTime = mArmTime;
                    mState->mPendingPhaseStart = mStart;
                    mState->mClockAtHandoff = mState->mArmTime ? *mState->mArmTime : mState->mLastArmTime;
                }
                mOldClockAtHandoff = mState->mClockAtHandoff;
            }
            const std::string prefix = std::string(group) + ": dagger ";
            const std::string animationPrefix = std::string(group) + ": ";
            const std::string side = right ? "right " : "left ";
            std::optional<float> authoredLoopStart;
            std::optional<float> authoredLoopStop;
            for (const auto& [time, key] : keys)
            {
                // AnimState learns generic loop keys only as playback reaches
                // them. This independent controller is constructed earlier and
                // must already know the authored bounds: a guard-idle wrap must
                // not scan forward through the later guard-out item commands.
                if (time >= start && time <= stop)
                {
                    if (key == animationPrefix + "loop start")
                        authoredLoopStart = time;
                    else if (key == animationPrefix + "loop stop")
                        authoredLoopStop = time;
                }
                if (time >= start && time <= stop && key == prefix + "item " + side + "reset")
                    mCommands.push_back({ time, right, false, true });
                if (right)
                {
                    if (key == prefix + "primitive right throw_in start")
                        mThrowIn.mStart = time;
                    else if (key == prefix + "primitive right throw_in stop")
                        mThrowIn.mStop = time;
                    else if (key == prefix + "primitive right throw_out start")
                        mThrowOut.mStart = time;
                    else if (key == prefix + "primitive right throw_out stop")
                        mThrowOut.mStop = time;
                    if (time >= start && time <= stop)
                    {
                        if (key == prefix + "item right throw_in")
                            mCommands.push_back({ time, true, false, false, DaggerThrowAction::ThrowIn });
                        else if (key == prefix + "item right throw_hold")
                            mCommands.push_back({ time, true, false, false, DaggerThrowAction::ThrowHold });
                        else if (key == prefix + "item right throw_out")
                            mCommands.push_back({ time, true, false, false, DaggerThrowAction::ThrowOut });
                    }
                }
                for (bool reverse : { false, true })
                {
                    const std::string direction = reverse ? "reverse " : "forward ";
                    for (bool fast : { false, true })
                    {
                        const std::string suffix = side + direction + (fast ? "fast" : "slow");
                        Primitive& primitive = mPrimitives[primitiveIndex(reverse, fast)];
                        if (key == prefix + "primitive " + suffix + " start")
                            primitive.mStart = time;
                        else if (key == prefix + "primitive " + suffix + " stop")
                            primitive.mStop = time;
                        if (time >= start && time <= stop && key == prefix + "item " + suffix)
                            mCommands.push_back({ time, reverse, fast, false });
                        if (time >= start && time <= stop && key == prefix + "item " + suffix + " keep direction")
                            mCommands.push_back({ time, reverse, fast, false });
                    }
                    if (time >= start && time <= stop && key == prefix + "item " + side + direction + "default")
                        mCommands.push_back({ time, reverse, false, false });
                }
            }
            if (authoredLoopStart && authoredLoopStop && *authoredLoopStop > *authoredLoopStart)
            {
                mLoopStart = *authoredLoopStart;
                mLoopStop = *authoredLoopStop;
            }
            mProbe = dynamic_cast<SceneUtil::KeyframeController*>(track->clone(osg::CopyOp::SHALLOW_COPY));
            mProbe->setSource(mProbeTime);
            mProbe->setFunction(nullptr);
        }

        bool valid() const
        {
            return std::all_of(mPrimitives.begin(), mPrimitives.end(), [](const Primitive& primitive) {
                return primitive.mStart >= 0.f && primitive.mStop > primitive.mStart;
            });
        }

        void operator()(NifOsg::MatrixTransform* node, osg::NodeVisitor* visitor)
        {
            const float now = std::clamp(*mArmTime, mStart, mStop);
            const bool samePhase = mState->mArmTime == mArmTime && mState->mPhaseStart == mStart;
            const unsigned int frame = visitor->getFrameStamp()->getFrameNumber();
            if (mState->mLastFrame != frame || !samePhase)
            {
                mAdvancedThisFrame = 0.f;
                const auto& environment = MWBase::Environment::get();
                const float simulationStep = environment.getWorld()->getTimeManager()->isPaused()
                    ? 0.f : environment.getFrameDuration();
                if (!mState->mInitialized)
                {
                    mState->mInitialized = true;
                    mState->mReverse = mRight;
                }
                if (!samePhase)
                {
                    // Old and new arm states can both advance in this frame,
                    // but the independent item has one simulation-time budget.
                    // Only old commands reached before handoff remain active.
                    if (mState->mArmTime)
                    {
                        const float previous = mOldClockAtHandoff;
                        if (previous >= mState->mLastArmTime)
                            timedRange(mState->mLastArmTime, previous, false,
                                std::min(simulationStep, previous - mState->mLastArmTime), mState->mCommands);
                        else if (mState->mLoopStop > mState->mLoopStart)
                        {
                            const float first = mState->mLoopStop - mState->mLastArmTime;
                            const float second = previous - mState->mLoopStart;
                            const float span = first + second;
                            const float budget = std::min(simulationStep, span);
                            const float firstBudget = span > 0.f ? budget * (first / span) : 0.f;
                            timedRange(mState->mLastArmTime, mState->mLoopStop, false, firstBudget, mState->mCommands);
                            timedRange(mState->mLoopStart, previous, true, budget - firstBudget, mState->mCommands);
                        }
                    }
                    // A charged hold may begin at the last windup pose. Its
                    // preceding .5 seconds were never played by this state.
                    timedRange(mEntry, now, true,
                        std::min(std::max(0.f, simulationStep - mAdvancedThisFrame), std::max(0.f, now - mEntry)),
                        mCommands);
                }
                else if (now >= mState->mLastArmTime)
                    timedRange(mState->mLastArmTime, now, false, simulationStep, mCommands);
                else if (mLoopStop > mLoopStart)
                {
                    const float first = mLoopStop - mState->mLastArmTime;
                    const float span = first + now - mLoopStart;
                    const float firstBudget = span > 0.f ? simulationStep * (first / span) : 0.f;
                    timedRange(mState->mLastArmTime, mLoopStop, false, firstBudget, mCommands);
                    timedRange(mLoopStart, now, true, simulationStep - firstBudget, mCommands);
                }
                // A frozen held arm pose still leaves the separate item
                // entity running. Add only time not consumed by an arm range;
                // paused rendering and a second traversal add no extra tick.
                advance(simulationStep - mAdvancedThisFrame);
                mState->mArmTime = mArmTime;
                mState->mLastArmTime = now;
                mState->mPhaseStart = mStart;
                mState->mLoopStart = mLoopStart;
                mState->mLoopStop = mLoopStop;
                mState->mCommands = mCommands;
                mState->mLastFrame = frame;
                mState->mPendingArmTime.reset();
            }
            auto transform = mTrack->getCurrentTransformation(visitor);
            if (mState->mThrowMode != DaggerItemState::ThrowMode::None && !hasThrowPrimitives())
            {
                // Left throw stance into an ordinary clip (e.g., jump attack, block, idle):
                // cleanly restore standard handle grip instead of sticking at the blade point.
                mState->mThrowMode = DaggerItemState::ThrowMode::None;
                mState->mReverse = mRight;
                mState->mFast = false;
                mState->mElapsed = 1000.f;
            }
            const bool usingThrowPrimitive = mState->mThrowMode != DaggerItemState::ThrowMode::None && hasThrowPrimitives();
            const Primitive& primitive = usingThrowPrimitive
                ? (mState->mThrowMode == DaggerItemState::ThrowMode::In ? mThrowIn : mThrowOut)
                : mPrimitives[primitiveIndex(mState->mReverse, mState->mFast)];
            mProbeTime->mTime = std::min(primitive.mStart + mState->mElapsed, primitive.mStop);
            auto item = mProbe->getCurrentTransformation(visitor);
            if (usingThrowPrimitive && item.mRotation && item.mTranslation && std::abs(mThrowShiftScale - 1.f) > 1e-3f)
            {
                // Scale the authored blade-tip shift proportionally to the equipped dagger's actual blade length.
                const osg::Matrix rotMat = osg::Matrix::rotate(*item.mRotation);
                const osg::Vec3f hiltRotated = osg::Matrix::transform3x3(osg::Vec3f(0.f, -3.25f, 0.f), rotMat);
                const osg::Vec3f tossOffset = *item.mTranslation + hiltRotated;
                item.mTranslation = tossOffset * mThrowShiftScale - hiltRotated;
            }
            if (mArmFrame && item.mRotation)
            {
                // This inert sibling is keyed and blended with the anatomical
                // hand. It is updated first and acts as the item's virtual
                // parent; its frame never passes through the item flip clock.
                osg::Matrix local = osg::Matrix::rotate(*item.mRotation);
                if (item.mTranslation)
                    local.setTrans(*item.mTranslation);
                local *= mArmFrame->getMatrix();
                node->setRotation(local.getRotate());
                node->setTranslation(local.getTrans());
            }
            else
            {
                if (item.mRotation)
                    node->setRotation(*item.mRotation);
                if (item.mTranslation)
                    node->setTranslation(*item.mTranslation);
                else if (transform.mTranslation)
                    node->setTranslation(*transform.mTranslation);
            }
            if (transform.mScale)
                node->setScale(*transform.mScale);
            traverse(node, visitor);
        }
    };

    bool isSlideArmBlendState(bool player, std::size_t boneGroup, std::string_view group, bool slideAttack)
    {
        return player && (boneGroup == MWRender::BoneGroup_LeftArm || boneGroup == MWRender::BoneGroup_RightArm)
            && (group == "brutal_slide" || (group == "weapononehand" && slideAttack));
    }

    std::shared_ptr<const SceneUtil::AnimBlendRules> slideArmBlendRules(
        std::string_view group, std::string_view startKey)
    {
        // Windup/release/follow disable and replay the same weapon group. The
        // intervening reset can briefly select slide without rendering it; do
        // not turn that bookkeeping transition into another strike-time blend.
        if (group == "weapononehand" && startKey != "slash start")
            return nullptr;
        static const std::shared_ptr<const SceneUtil::AnimBlendRules> rules = std::make_shared<SceneUtil::AnimBlendRules>(
            std::vector<SceneUtil::AnimBlendRules::BlendRule>{
                { "brutal_slide", "*", "weapononehand", "slash *", .08f, "sineOut" },
                { "weapononehand", "*", "brutal_slide", "*", .08f, "sineOut" },
            });
        return rules;
    }

    std::shared_ptr<const SceneUtil::AnimBlendRules> npcGuardRaiseBlendRules()
    {
        // Snappy smooth raise into adaptive guard so reactive blocks physically
        // reach the intercept pose before incoming swings instead of lingering
        // through the generic locomotion crossfade.
        static const std::shared_ptr<const SceneUtil::AnimBlendRules> rules = std::make_shared<SceneUtil::AnimBlendRules>(
            std::vector<SceneUtil::AnimBlendRules::BlendRule>{
                { "*", "*", "*", "*", .09f, "sineInOut" },
            });
        return rules;
    }

    std::shared_ptr<const SceneUtil::AnimBlendRules> npcClashGuardRaiseBlendRules()
    {
        // Inside 0.10x adrenaline clash slow-motion (started only once slow-mo dt is active),
        // 0.045s sim is 0.45s of smooth real-time motion with zero-slope sineInOut entry/exit
        // directly from the NPC's live pose.
        static const std::shared_ptr<const SceneUtil::AnimBlendRules> rules = std::make_shared<SceneUtil::AnimBlendRules>(
            std::vector<SceneUtil::AnimBlendRules::BlendRule>{
                { "*", "*", "*", "*", .045f, "sineInOut" },
            });
        return rules;
    }

    std::shared_ptr<const SceneUtil::AnimBlendRules> npcFallbackPoseRules(bool locomotion, bool weapon)
    {
        static const std::shared_ptr<const SceneUtil::AnimBlendRules> movement = std::make_shared<SceneUtil::AnimBlendRules>(
            std::vector<SceneUtil::AnimBlendRules::BlendRule>{
                { "*", "*", "*", "*", .2f, "linear" },
            });
        static const std::shared_ptr<const SceneUtil::AnimBlendRules> immediate = std::make_shared<SceneUtil::AnimBlendRules>(
            std::vector<SceneUtil::AnimBlendRules::BlendRule>{
                { "*", "*", "*", "*", 0.f, "linear" },
            });
        static const std::shared_ptr<const SceneUtil::AnimBlendRules> combat = std::make_shared<SceneUtil::AnimBlendRules>(
            std::vector<SceneUtil::AnimBlendRules::BlendRule>{
                { "*", "*", "*", "*", .1f, "linear" },
            });
        return locomotion ? movement : weapon ? combat : immediate;
    }

    class UnkeyedNpcRoot : public SceneUtil::NodeCallback<UnkeyedNpcRoot, NifOsg::MatrixTransform*>
    {
        Nif::Matrix3 mBind;
        osg::Quat mFrom;
        std::optional<double> mStart;
    public:
        UnkeyedNpcRoot(const Nif::Matrix3& bind, const Nif::Matrix3& from)
            : mBind(bind), mFrom(from.toOsgMatrix().getRotate()) {}
        void operator()(NifOsg::MatrixTransform* node, osg::NodeVisitor* visitor)
        {
            // mRotationScale is animated, not the skeleton's bind orientation.
            // Return to the immutable bind pose before applying procedural yaw.
            const double now = visitor->getFrameStamp()->getSimulationTime();
            if (!mStart)
                mStart = now;
            const float weight = std::clamp(static_cast<float>((now - *mStart) / .1), 0.f, 1.f);
            if (weight < 1.f)
            {
                osg::Quat rotation;
                rotation.slerp(weight, mFrom, mBind.toOsgMatrix().getRotate());
                node->setRotation(rotation);
            }
            else
                node->setRotation(mBind);
            traverse(node, visitor);
        }
    };

    std::shared_ptr<const SceneUtil::AnimBlendRules> clinchArmBlendRules(
        const std::shared_ptr<const SceneUtil::AnimBlendRules>& base, bool farArms)
    {
        // Layer clinch blend rules on top of the active animation source's rules so
        // starting an attack (idle1h -> weapononehand) during mBrutalClinchBlendOut
        // retains its authored transition instead of snapping with duration 0.
        // Dagger/staff far-arm contests use linear .2s fades; standard swords use sineOut.
        static const auto bareStandard = std::make_shared<SceneUtil::AnimBlendRules>(
            std::vector<SceneUtil::AnimBlendRules::BlendRule>{
                { "*", "*", "brutal_clinch*", "*", .2f, "sineOut" },
                { "brutal_clinch*", "*", "*", "*", .16f, "sineOut" },
            });
        static const auto bareFar = std::make_shared<SceneUtil::AnimBlendRules>(
            std::vector<SceneUtil::AnimBlendRules::BlendRule>{
                { "*", "*", "brutal_clinch*", "*", .2f, "linear" },
                { "brutal_clinch*", "*", "*", "*", .2f, "linear" },
            });
        const auto& overlay = farArms ? bareFar : bareStandard;
        if (!base)
            return overlay;
        // Cache the last layered result per (base, farArms) to avoid per-transition heap copies.
        struct CachedClinchRules
        {
            std::weak_ptr<const SceneUtil::AnimBlendRules> mBase;
            bool mFarArms = false;
            std::shared_ptr<const SceneUtil::AnimBlendRules> mLayered;
        };
        static thread_local CachedClinchRules cache;
        if (cache.mFarArms == farArms && cache.mLayered && cache.mBase.lock() == base)
            return cache.mLayered;
        auto rules = std::make_shared<SceneUtil::AnimBlendRules>(*base);
        rules->addOverrideRules(*overlay);
        cache.mBase = base;
        cache.mFarArms = farArms;
        cache.mLayered = rules;
        return rules;
    }

    std::shared_ptr<const SceneUtil::AnimBlendRules> playerHeldBlendRules()
    {
        // Smoothly lower the first-person arms and weapon seeded by preparePlayerDeathPose()
        // into brutal_player_held instead of popping them out of frame in a single frame.
        static const std::shared_ptr<const SceneUtil::AnimBlendRules> rules = std::make_shared<SceneUtil::AnimBlendRules>(
            std::vector<SceneUtil::AnimBlendRules::BlendRule>{
                { "*", "*", "brutal_player_held", "*", .24f, "sineOut" },
            });
        return rules;
    }

    struct ReleasedSource
    {
        osg::ref_ptr<osg::Geometry> geometry;
        osg::NodePath path;
        uint32_t ordinal = 0;
        uint32_t recordIndex = std::numeric_limits<uint32_t>::max();
        bool plain = false;
    };

    class ReleasedSourcesVisitor final : public osg::NodeVisitor
    {
    public:
        std::vector<ReleasedSource> sources;
        bool hasParticles = false;
        std::map<std::string, uint32_t> ordinals;

        ReleasedSourcesVisitor() : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
        { setNodeMaskOverride(~0u); }

        void apply(osg::Drawable& drawable) override
        {
            osg::ref_ptr<osg::Geometry> source;
            if (auto* rig = dynamic_cast<SceneUtil::RigGeometry*>(&drawable))
                source = rig->getSourceGeometry();
            else if (auto* morph = dynamic_cast<SceneUtil::MorphGeometry*>(&drawable))
                source = morph->getSourceGeometry();
            else
                source = drawable.asGeometry();
            if (!source)
            {
                hasParticles |= dynamic_cast<const osgParticle::ParticleSystem*>(&drawable) != nullptr;
                return;
            }
            ReleasedSource entry;
            entry.plain = dynamic_cast<SceneUtil::RigGeometry*>(&drawable) == nullptr
                && dynamic_cast<SceneUtil::MorphGeometry*>(&drawable) == nullptr;
            entry.geometry = source;
            entry.path = getNodePath();
            entry.ordinal = ordinals[source->getName()]++;
            for (auto it = entry.path.rbegin(); it != entry.path.rend(); ++it)
                if ((*it)->getUserValue("recordIndex", entry.recordIndex))
                    break;
            sources.push_back(std::move(entry));
        }
    };

    osg::ref_ptr<osg::Group> restoreReleasedEquipment(osg::Node& sourceRoot,
        const ESM::ReleasedEquipmentState& saved, const MWWorld::Ptr& ptr, bool allowLight)
    {
        if (!saved.valid())
            throw std::runtime_error("Invalid released equipment render snapshot");
        ReleasedSourcesVisitor visitor;
        sourceRoot.accept(visitor);
        // Hopesfire has a live emitter as well as solid geometry. Reattach
        // the effect only if the solid parts still agree on a rigid pose.
        bool keepParticles = (allowLight && ptr.getType() == ESM::Light::sRecordId)
            || (visitor.hasParticles && ptr.getType() == ESM::Weapon::sRecordId);
        std::vector<std::pair<const ReleasedSource*, bool>> matches;
        matches.reserve(saved.mDrawables.size());
        std::set<const ReleasedSource*> used;
        std::size_t compatibilityBudget = ESM::ReleasedEquipmentState::MaxVertices;
        std::optional<osg::Matrixd> rigidRoot;
        for (const auto& drawable : saved.mDrawables)
        {
            const ReleasedSource* found = nullptr;
            bool nativeStaticArrays = false;
            for (const auto& entry : visitor.sources)
            {
                if (entry.geometry->getName() != drawable.mSourceName
                    || !entry.geometry->getVertexArray()
                    || entry.geometry->getVertexArray()->getNumElements() != drawable.mSourceVertexCount
                    || MWRender::releasedEquipmentTopologyHash(*entry.geometry) != drawable.mSourceTopologyHash)
                    continue;
                const bool hasRecord = drawable.mSourceRecordIndex != std::numeric_limits<uint32_t>::max();
                if ((hasRecord && entry.recordIndex != drawable.mSourceRecordIndex)
                    || (!hasRecord && entry.ordinal != drawable.mSourceOrdinal))
                    continue;
                if (found)
                    throw std::runtime_error("Ambiguous released equipment source geometry");
                found = &entry;
            }
            if (!found)
            {
                for (const auto& entry : visitor.sources)
                {
                    if (!entry.plain || used.contains(&entry) || !entry.geometry->getVertexArray()
                        || entry.geometry->getVertexArray()->getNumElements() != drawable.mSourceVertexCount) continue;
                    if (drawable.mVertices.size() > compatibilityBudget)
                        throw std::runtime_error("Static released equipment compatibility budget exceeded");
                    compatibilityBudget -= drawable.mVertices.size();
                    if (!MWRender::releasedEquipmentStaticVerticesMatch(*entry.geometry, drawable)) continue;
                    if (found) throw std::runtime_error("Ambiguous static released equipment source geometry");
                    found = &entry;
                }
                nativeStaticArrays = found != nullptr;
            }
            if (!found || !used.insert(found).second)
                throw std::runtime_error("Released equipment source mesh changed or is unavailable");

            if (keepParticles)
            {
                osg::Matrixd modelFromSource;
                keepParticles = found->plain && MWRender::releasedEquipmentStaticVerticesMatch(*found->geometry, drawable)
                    && modelFromSource.invert(osg::computeLocalToWorld(found->path));
                const osg::Matrixd transform = modelFromSource * osg::Matrixd(drawable.mTransform.data());
                if (keepParticles && rigidRoot)
                {
                    for (int row = 0; row < 4; ++row)
                        for (int column = 0; column < 4; ++column)
                            keepParticles &= std::abs((*rigidRoot)(row, column) - transform(row, column)) < .0001;
                }
                else if (keepParticles)
                    rigidRoot = transform;
            }

            matches.emplace_back(found, nativeStaticArrays);
        }
        if (keepParticles && rigidRoot)
        {
            // Keep the original particle controllers on the falling item.
            SceneUtil::AssignControllerSourcesVisitor assign(std::make_shared<SceneUtil::FrameTimeSource>());
            sourceRoot.accept(assign);
            osg::ref_ptr<osg::MatrixTransform> model = new osg::MatrixTransform(*rigidRoot);
            model->addChild(&sourceRoot);
            return model;
        }

        // Allocate baked geometry only after ruling out reuse of the whole model.
        osg::ref_ptr<osg::Group> result = new osg::Group;
        result->setName("Released equipment");
        for (std::size_t i = 0; i < matches.size(); ++i)
        {
            const auto& [found, nativeStaticArrays] = matches[i];
            const auto& drawable = saved.mDrawables[i];
            osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry(*found->geometry, osg::CopyOp::SHALLOW_COPY);
            geometry->setUserDataContainer(found->geometry->getUserDataContainer()
                ? static_cast<osg::UserDataContainer*>(found->geometry->getUserDataContainer()->clone(osg::CopyOp::SHALLOW_COPY))
                : new osg::DefaultUserDataContainer);
            SceneUtil::addTemplateRef(*geometry, found->geometry);
            osg::ref_ptr<osg::VertexBufferObject> vbo = new osg::VertexBufferObject;
            vbo->setUsage(GL_STATIC_DRAW_ARB);
            geometry->setSupportsDisplayList(false);
            geometry->setUseVertexBufferObjects(true);
            osg::ref_ptr<osg::Vec3Array> positions = new osg::Vec3Array;
            positions->setVertexBufferObject(vbo);
            positions->reserve(drawable.mVertices.size());
            if (nativeStaticArrays)
                *positions = *static_cast<const osg::Vec3Array*>(found->geometry->getVertexArray());
            else for (const auto& v : drawable.mVertices)
                    positions->push_back(osg::Vec3f(v[0], v[1], v[2]));
            positions->setVertexBufferObject(vbo);
            geometry->setVertexArray(positions);
            osg::ref_ptr<osg::Vec3Array> normals = new osg::Vec3Array;
            normals->setVertexBufferObject(vbo);
            if (nativeStaticArrays && !drawable.mNormals.empty())
                *normals = *static_cast<const osg::Vec3Array*>(found->geometry->getNormalArray());
            else for (const auto& v : drawable.mNormals)
                    normals->push_back(osg::Vec3f(v[0], v[1], v[2]));
            normals->setVertexBufferObject(vbo);
            if (drawable.mNormals.empty())
                geometry->setNormalArray(nullptr, osg::Array::BIND_OFF);
            else
                geometry->setNormalArray(normals, drawable.mNormals.size() == 1
                    ? osg::Array::BIND_OVERALL : osg::Array::BIND_PER_VERTEX);
            if (!drawable.mTangents.empty())
            {
                osg::ref_ptr<osg::Vec4Array> tangents = new osg::Vec4Array;
                tangents->setVertexBufferObject(vbo);
                if (nativeStaticArrays)
                    *tangents = *static_cast<const osg::Vec4Array*>(found->geometry->getTexCoordArray(7));
                else for (const auto& v : drawable.mTangents)
                        tangents->push_back(osg::Vec4f(v[0], v[1], v[2], v[3]));
                tangents->setVertexBufferObject(vbo);
                geometry->setTexCoordArray(7, tangents, osg::Array::BIND_PER_VERTEX);
            }
            else
                geometry->setTexCoordArray(7, nullptr);
            geometry->setStateSet(found->geometry->getStateSet()
                ? new osg::StateSet(*found->geometry->getStateSet(), osg::CopyOp::SHALLOW_COPY)
                : new osg::StateSet);
            geometry->setUpdateCallback(nullptr);
            geometry->setCullCallback(nullptr);
            geometry->setComputeBoundingBoxCallback(nullptr);
            geometry->setComputeBoundingSphereCallback(nullptr);
            geometry->setDataVariance(osg::Object::STATIC);
            geometry->dirtyBound();

            // Keep the source material/texture hierarchy and the exact evaluated
            // residual affine. This also preserves the normal-map basis under
            // race scaling/reflection; a baked orthogonal TBN cannot do that.
            osg::Group* parent = result;
            for (const auto* node : found->path)
            {
                if (node == found->geometry.get())
                    continue;
                if (const auto* state = node->getStateSet())
                {
                    osg::ref_ptr<osg::Group> layer = new osg::Group;
                    layer->setStateSet(const_cast<osg::StateSet*>(state));
                    parent->addChild(layer);
                    parent = layer;
                }
            }
            geometry->getOrCreateStateSet()->setAttributeAndModes(
                new osg::FrontFace(drawable.mClockwise ? osg::FrontFace::CLOCKWISE : osg::FrontFace::COUNTER_CLOCKWISE),
                osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE);
            osg::ref_ptr<osg::MatrixTransform> affine
                = new osg::MatrixTransform(osg::Matrixf(drawable.mTransform.data()));
            parent->addChild(affine);
            affine->addChild(geometry);
        }
        return result;
    }

    /// Removes all particle systems and related nodes in a subgraph.
    class RemoveParticlesVisitor : public osg::NodeVisitor
    {
    public:
        RemoveParticlesVisitor()
            : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
        {
        }

        void apply(osg::Node& node) override
        {
            if (dynamic_cast<osgParticle::ParticleProcessor*>(&node))
                mToRemove.emplace_back(&node);

            traverse(node);
        }

        void apply(osg::Drawable& drw) override
        {
            if (osgParticle::ParticleSystem* partsys = dynamic_cast<osgParticle::ParticleSystem*>(&drw))
                mToRemove.emplace_back(partsys);
        }

        void remove()
        {
            for (osg::Node* node : mToRemove)
            {
                // FIXME: a Drawable might have more than one parent
                if (node->getNumParents())
                    node->getParent(0)->removeChild(node);
            }
            mToRemove.clear();
        }

    private:
        std::vector<osg::ref_ptr<osg::Node>> mToRemove;
    };

    class DayNightCallback : public SceneUtil::NodeCallback<DayNightCallback, osg::Switch*>
    {
    public:
        void operator()(osg::Switch* node, osg::NodeVisitor* nv)
        {
            unsigned int state = MWBase::Environment::get().getWorld()->getNightDayMode();
            const unsigned int newState = node->getNumChildren() > state ? state : 0;

            const osg::Switch::ValueList& values = node->getValueList();
            if (newState >= values.size() || !values[newState] || std::count(values.begin(), values.end(), true) != 1)
                node->setSingleChildOn(newState);

            traverse(node, nv);
        }
    };

    class AddSwitchCallbacksVisitor : public osg::NodeVisitor
    {
    public:
        AddSwitchCallbacksVisitor()
            : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
        {
        }

        void apply(osg::Switch& switchNode) override
        {
            if (switchNode.getName() == Constants::NightDayLabel)
                switchNode.addUpdateCallback(new DayNightCallback());

            traverse(switchNode);
        }
    };

    class HarvestVisitor : public osg::NodeVisitor
    {
    public:
        HarvestVisitor()
            : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
        {
        }

        void apply(osg::Switch& node) override
        {
            if (node.getName() == Constants::HerbalismLabel)
            {
                node.setSingleChildOn(1);
            }

            traverse(node);
        }
    };

    bool equalsParts(std::string_view value, std::string_view s1, std::string_view s2, std::string_view s3 = {})
    {
        if (value.starts_with(s1))
        {
            value = value.substr(s1.size());
            if (value.starts_with(s2))
                return value.substr(s2.size()) == s3;
        }
        return false;
    }

    float calcAnimVelocity(const SceneUtil::TextKeyMap& keys, SceneUtil::KeyframeController* nonaccumctrl,
        const osg::Vec3f& accum, std::string_view groupname)
    {
        float starttime = std::numeric_limits<float>::max();
        float stoptime = 0.0f;

        // Pick the last Loop Stop key and the last Loop Start key.
        // This is required because of broken text keys in AshVampire.nif.
        // It has *two* WalkForward: Loop Stop keys at different times, the first one is used for stopping playback
        // but the animation velocity calculation uses the second one.
        // As result the animation velocity calculation is not correct, and this incorrect velocity must be replicated,
        // because otherwise the Creature's Speed (dagoth uthol) would not be sufficient to move fast enough.
        auto keyiter = keys.rbegin();
        while (keyiter != keys.rend())
        {
            if (equalsParts(keyiter->second, groupname, ": start")
                || equalsParts(keyiter->second, groupname, ": loop start"))
            {
                starttime = keyiter->first;
                break;
            }
            ++keyiter;
        }
        keyiter = keys.rbegin();
        while (keyiter != keys.rend())
        {
            if (equalsParts(keyiter->second, groupname, ": stop"))
                stoptime = keyiter->first;
            else if (equalsParts(keyiter->second, groupname, ": loop stop"))
            {
                stoptime = keyiter->first;
                break;
            }
            ++keyiter;
        }

        if (stoptime > starttime)
        {
            osg::Vec3f startpos = osg::componentMultiply(nonaccumctrl->getTranslation(starttime), accum);
            osg::Vec3f endpos = osg::componentMultiply(nonaccumctrl->getTranslation(stoptime), accum);

            return (startpos - endpos).length() / (stoptime - starttime);
        }

        return 0.0f;
    }

    class GetExtendedBonesVisitor : public osg::NodeVisitor
    {
    public:
        GetExtendedBonesVisitor()
            : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
        {
        }

        void apply(osg::Node& node) override
        {
            if (SceneUtil::hasUserDescription(&node, "CustomBone"))
            {
                mFoundBones.emplace_back(&node, node.getParent(0));
                return;
            }

            traverse(node);
        }

        std::vector<std::pair<osg::Node*, osg::Group*>> mFoundBones;
    };

    class RemoveFinishedCallbackVisitor : public SceneUtil::RemoveVisitor
    {
    public:
        bool mHasMagicEffects;

        RemoveFinishedCallbackVisitor()
            : RemoveVisitor()
            , mHasMagicEffects(false)
        {
        }

        void apply(osg::Node& node) override { traverse(node); }

        void apply(osg::MatrixTransform& node) override
        {
            traverse(node);

            osg::Callback* callback = node.getUpdateCallback();
            if (callback)
            {
                // We should remove empty transformation nodes and finished callbacks here
                MWRender::UpdateVfxCallback* vfxCallback = dynamic_cast<MWRender::UpdateVfxCallback*>(callback);
                if (vfxCallback)
                {
                    if (vfxCallback->mFinished)
                        mToRemove.emplace_back(node.asNode(), node.getParent(0));
                    else
                        mHasMagicEffects = true;
                }
            }
        }

        void apply(osg::Geometry&) override {}
    };

    class RemoveCallbackVisitor : public SceneUtil::RemoveVisitor
    {
    public:
        bool mHasMagicEffects;

        RemoveCallbackVisitor()
            : RemoveVisitor()
            , mHasMagicEffects(false)
            , mFinishFreshOnRagdoll(false)
        {
        }

        RemoveCallbackVisitor(std::string_view effectId, bool finishFreshOnRagdoll = false)
            : RemoveVisitor()
            , mHasMagicEffects(false)
            , mEffectId(effectId)
            , mFinishFreshOnRagdoll(finishFreshOnRagdoll)
        {
        }

        void apply(osg::Node& node) override { traverse(node); }

        void apply(osg::MatrixTransform& node) override
        {
            traverse(node);

            osg::Callback* callback = node.getUpdateCallback();
            if (callback)
            {
                MWRender::UpdateVfxCallback* vfxCallback = dynamic_cast<MWRender::UpdateVfxCallback*>(callback);
                if (vfxCallback)
                {
                    bool toRemove = mEffectId == "";
                    if (!toRemove && vfxCallback->mParams.mEffectId == mEffectId)
                    {
                        if (vfxCallback->mParams.mLoop)
                        {
                            // Ragdoll death completes on the next frame instead of playing a
                            // ~1.5s death clip, so ActiveSpells::clear() removes hit VFX ~15ms
                            // after impact. Let a freshly started hit VFX finish one cycle.
                            if (mFinishFreshOnRagdoll && !vfxCallback->mHasLooped)
                                vfxCallback->mParams.mLoop = false;
                            else
                                toRemove = true;
                        }
                        // Non-looping hit bursts finish naturally via RemoveFinishedCallbackVisitor.
                    }
                    if (toRemove)
                        mToRemove.emplace_back(node.asNode(), node.getParent(0));
                    else
                        mHasMagicEffects = true;
                }
            }
        }

        void apply(osg::Geometry&) override {}

    private:
        std::string_view mEffectId;
        bool mFinishFreshOnRagdoll;
    };

    class FindVfxCallbacksVisitor : public osg::NodeVisitor
    {
    public:
        std::vector<MWRender::UpdateVfxCallback*> mCallbacks;

        FindVfxCallbacksVisitor()
            : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
        {
        }

        FindVfxCallbacksVisitor(std::string_view effectId)
            : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
            , mEffectId(effectId)
        {
        }

        void apply(osg::Node& node) override { traverse(node); }

        void apply(osg::MatrixTransform& node) override
        {
            osg::Callback* callback = node.getUpdateCallback();
            if (callback)
            {
                MWRender::UpdateVfxCallback* vfxCallback = dynamic_cast<MWRender::UpdateVfxCallback*>(callback);
                if (vfxCallback)
                {
                    if (mEffectId == "" || vfxCallback->mParams.mEffectId == mEffectId)
                    {
                        mCallbacks.push_back(vfxCallback);
                    }
                }
            }
            traverse(node);
        }

        void apply(osg::Geometry&) override {}

    private:
        std::string_view mEffectId;
    };

    void assignBoneBlendCallbackRecursive(MWRender::BoneAnimBlendController* controller, osg::Node* parent, bool isRoot)
    {
        // Attempt to cast node to an osgAnimation::Bone
        if (!isRoot && dynamic_cast<osgAnimation::Bone*>(parent))
        {
            // Wrapping in a custom callback object allows for nested callback chaining, otherwise it has link to self
            // issues we need to share the base BoneAnimBlendController as that contains blending information and is
            // guaranteed to update before
            osgAnimation::Bone* bone = static_cast<osgAnimation::Bone*>(parent);
            osg::ref_ptr<osg::Callback> cb = new MWRender::BoneAnimBlendControllerWrapper(controller, bone);

            // Ensure there is no other AnimBlendController - this can happen when using
            // multiple animations with different roots, such as NPC animation
            osg::Callback* updateCb = bone->getUpdateCallback();
            while (updateCb)
            {
                if (dynamic_cast<MWRender::BoneAnimBlendControllerWrapper*>(updateCb))
                {
                    osg::ref_ptr<osg::Callback> nextCb = updateCb->getNestedCallback();
                    bone->removeUpdateCallback(updateCb);
                    updateCb = nextCb;
                }
                else
                {
                    updateCb = updateCb->getNestedCallback();
                }
            }

            // Find UpdateBone callback and bind to just after that (order is important)
            // NOTE: if it doesn't have an UpdateBone callback, we shouldn't be doing blending!
            updateCb = bone->getUpdateCallback();
            while (updateCb)
            {
                if (dynamic_cast<osgAnimation::UpdateBone*>(updateCb))
                {
                    // Override the immediate callback after the UpdateBone
                    osg::ref_ptr<osg::Callback> lastCb = updateCb->getNestedCallback();
                    updateCb->setNestedCallback(cb);
                    if (lastCb)
                        cb->setNestedCallback(lastCb);
                    break;
                }

                updateCb = updateCb->getNestedCallback();
            }
        }

        // Traverse child bones if this is a group
        osg::Group* group = parent->asGroup();
        if (group)
            for (unsigned int i = 0; i < group->getNumChildren(); ++i)
                assignBoneBlendCallbackRecursive(controller, group->getChild(i), false);
    }
}

namespace MWRender
{
    class TransparencyUpdater : public SceneUtil::StateSetUpdater
    {
    public:
        TransparencyUpdater(float actorFade, float alpha)
            : mActorFade(actorFade)
            , mAlpha(alpha)
        {
        }

        void setAlpha(float actorFade, float alpha)
        {
            mActorFade = actorFade;
            mAlpha = alpha;
        }

    protected:
        void setDefaults(osg::StateSet* stateset) override
        {
            osg::BlendFunc* blendfunc(new osg::BlendFunc);
            stateset->setAttributeAndModes(blendfunc, osg::StateAttribute::ON);

            stateset->setRenderingHint(osg::StateSet::TRANSPARENT_BIN);
            stateset->setRenderBinMode(osg::StateSet::OVERRIDE_RENDERBIN_DETAILS);

            stateset->addUniform(new osg::Uniform("alpha", mAlpha));
            stateset->addUniform(new osg::Uniform("actorFade", mActorFade));
        }

        void apply(osg::StateSet* stateset, osg::NodeVisitor* /*nv*/) override
        {
            stateset->getUniform("actorFade")->set(mActorFade);
            stateset->getUniform("alpha")->set(mAlpha);
        }

    private:
        float mActorFade;
        float mAlpha;
    };

    namespace
    {
        bool isImportedNpcAnimation(std::string_view path)
        {
            return path.starts_with("animations/brutal_paired/") || path.starts_with("animations/brutal_npc/")
                || path.starts_with("animations/brutal_npc_bow/") || path.starts_with("animations/brutal_npc_bow_orc/")
                || path.starts_with("animations/brutal_npc_beast/")
                || path.starts_with("animations/brutal_npc_wounded/");
        }

        // Only immutable resources can be loaded in parallel. The actor, scene graph
        // and animation priority order are all handled by the calling thread.
        void loadNpcAnimationClips(Resource::ResourceSystem& resources, std::vector<NpcAnimationClip>& clips)
        {
            auto* keyframes = resources.getKeyframeManager();
            size_t missing = 0;
            for (auto& clip : clips)
            {
                clip.mKeyframes = keyframes->getIfCached(clip.mName);
                if (!clip.mKeyframes)
                    ++missing;
            }

            // Subsequent actors normally hit the cache. Avoid launching tasks
            // for them or for a few extra clips supplied by a mod.
            constexpr size_t minFilesPerThread = 16;
            const size_t threads = missing < 2 * minFilesPerThread ? 1
                : std::min<size_t>({ missing / minFilesPerThread, 4, std::thread::hardware_concurrency() });
            if (threads < 2)
            {
                SceneUtil::AnimBlendRules::ParseCache parsed;
                for (auto& clip : clips)
                    clip.load(resources, parsed);
                return;
            }

            std::atomic_size_t next = 0;
            const auto run = [&] {
                SceneUtil::AnimBlendRules::ParseCache parsed;
                for (;;)
                {
                    const size_t index = next.fetch_add(1, std::memory_order_relaxed);
                    if (index >= clips.size())
                        return;
                    clips[index].load(resources, parsed);
                }
            };
            std::vector<std::future<void>> tasks;
            for (size_t i = 1; i < threads; ++i)
                tasks.emplace_back(std::async(std::launch::async | std::launch::deferred, run));
            run();
            for (auto& task : tasks)
                task.get();
        }
    }

    // One directory on one skeleton. Mounts and even the skeleton itself can change
    // between loads, so never reuse a binding across calls to loadAdditionalAnimations.
    struct Animation::AnimSourceBatch
    {
        struct Binding
        {
            std::string mBone;
            size_t mMask;
        };
        struct Layout
        {
            // Indexed in the immutable controller map's iteration order.
            std::vector<Binding> mTracks;
            std::vector<Binding> mRoots;
            std::vector<std::string> mMissing;
        };
        // Keys refer to the immutable keyframes held by the registered sources.
        std::unordered_map<std::string_view, std::shared_ptr<const Layout>> mLayouts;
        bool mAssignedSources = false;
        bool mCreatureSpecial = false;
        NpcAnimationClip* mPrepared = nullptr;
    };

    struct Animation::AnimSource
    {
        std::shared_ptr<const SceneUtil::KeyframeHolder> mKeyframes;

        typedef std::map<std::string, osg::ref_ptr<SceneUtil::KeyframeController>> ControllerMap;

        ControllerMap mControllerMap[sNumBlendMasks];

        // The immutable tracks belong to mKeyframes. Only a selected clip needs
        // per-actor controller copies and clocks for its non-root tracks.
        using Track = SceneUtil::KeyframeHolder::KeyframeControllerMap::value_type;
        std::shared_ptr<const AnimSourceBatch::Layout> mPendingTracks;

        void bindTrack(const Animation& owner, const Track& track, const std::string& bone, size_t mask)
        {
            osg::ref_ptr<SceneUtil::KeyframeController> cloned
                = osg::clone(track.second.get(), osg::CopyOp::SHALLOW_COPY);
            cloned->setSource(owner.mAnimationTimePtr[mask]);
            mControllerMap[mask].emplace(bone, std::move(cloned));
        }

        void bindPendingTracks(const Animation& owner)
        {
            if (!mPendingTracks)
                return;
            auto track = mKeyframes->mKeyframeControllers.begin();
            for (const auto& binding : mPendingTracks->mTracks)
            {
                if (binding.mMask != sNumBlendMasks)
                    bindTrack(owner, *track, binding.mBone, binding.mMask);
                ++track;
            }
            mPendingTracks.reset();
        }

        // Optional view-only controller in a player attack KF. Owned by mKeyframes.
        const NifOsg::KeyframeController* mAttackView = nullptr;

        const SceneUtil::TextKeyMap& getTextKeys() const;

        std::shared_ptr<const SceneUtil::AnimBlendRules> mAnimBlendRules;
        bool mImportedNpcBlending = false;
        bool mCreatureMeleeSource = false;
        bool mNpcPairedReaction = false;
        bool mImportedFamilyArms = false;
        bool mImportedFarArms = false; // Dagger and staff sets: see familyClinchArmBlendRules.
        bool mImportedDaggerArms = false;
        bool mImportedPairedArms = false;
        bool mRemapWeaponTime = false;
        bool mNpcCombatWalk = false;
        bool mNpcHumanGait = false;
        std::string mNpcPairedFamily;
        // Dark Messiah's wounded NPC set: the same group names, used only while the actor is wounded.
        bool mBrutalWounded = false;
        // Timing/text-key-only source that drives mirrored body-awareness/shadow clips
        // without overriding controllers on the primary first-person arm skeleton.
        bool mBodySyncOnly = false;
        // Full-loop foot contacts, computed once from this source's own keys.
        std::map<std::string, std::array<float, 2>, std::less<>> mCombatGaitPhases;
        std::map<std::weak_ptr<float>, float, std::owner_less<std::weak_ptr<float>>> mDaggerClockStarts;
    };

    namespace
    {
        std::optional<osg::Vec3f> computeNodePosInAncestor(osg::Node* node, osg::Node* ancestor)
        {
            if (!node || !ancestor)
                return std::nullopt;
            osg::NodePathList paths = node->getParentalNodePaths(ancestor);
            for (osg::NodePath& path : paths)
            {
                if (path.empty() || path.front() != ancestor)
                    continue;
                path.erase(path.begin());
                return osg::Vec3f(osg::computeLocalToWorld(path).getTrans());
            }
            return std::nullopt;
        }
    }

    void UpdateVfxCallback::operator()(osg::Node* node, osg::NodeVisitor* nv)
    {
        if (!mFinished && mParams.mTrackRagdollTorso)
        {
            if (auto* pat = dynamic_cast<osg::MatrixTransform*>(node))
            {
                if (mParams.mRagdollActive && *mParams.mRagdollActive)
                {
                    osg::ref_ptr<osg::Node> bone;
                    osg::ref_ptr<osg::Group> root;
                    if (mParams.mRagdollTrackBone.lock(bone) && mParams.mInsertRoot.lock(root))
                    {
                        if (auto torsoLocal = computeNodePosInAncestor(bone.get(), root.get()))
                        {
                            osg::Vec3f offset = *torsoLocal - mParams.mStandingTrackLocal;
                            // Keep hit VFX (authored around z=75..92) resting on top of a fallen
                            // corpse (~z=25..42 above floor) instead of clipping below the ground.
                            offset.z() = std::clamp(offset.z(), -50.f, 80.f);
                            auto matrix = pat->getMatrix();
                            matrix.setTrans(mParams.mBaseOffset + offset);
                            pat->setMatrix(matrix);
                        }
                    }
                }
                else
                {
                    auto matrix = pat->getMatrix();
                    matrix.setTrans(mParams.mBaseOffset);
                    pat->setMatrix(matrix);
                }
            }
        }

        traverse(node, nv);

        if (mFinished)
            return;

        double newTime = nv->getFrameStamp()->getSimulationTime();
        if (mStartingTime == 0)
        {
            mStartingTime = newTime;
            return;
        }

        double duration = newTime - mStartingTime;
        mStartingTime = newTime;

        mParams.mAnimTime->addTime(static_cast<float>(duration));
        if (mParams.mAnimTime->getTime() >= mParams.mMaxControllerLength)
        {
            if (mParams.mLoop)
            {
                mHasLooped = true;
                // Start from the beginning again; carry over the remainder
                // Not sure if this is actually needed, the controller function might already handle loops
                float remainder = mParams.mAnimTime->getTime() - mParams.mMaxControllerLength;
                mParams.mAnimTime->resetTime(remainder);
            }
            else
            {
                // Hide effect immediately
                node->setNodeMask(0);
                mFinished = true;
            }
        }
    }

    class ResetAccumRootCallback : public SceneUtil::NodeCallback<ResetAccumRootCallback, osg::MatrixTransform*>
    {
    public:
        void operator()(osg::MatrixTransform* transform, osg::NodeVisitor* nv)
        {
            osg::Matrix mat = transform->getMatrix();
            osg::Vec3f position = mat.getTrans();
            position = osg::componentMultiply(mResetAxes, position);
            mat.setTrans(position);
            transform->setMatrix(mat);

            traverse(transform, nv);
        }

        void setAccumulate(const osg::Vec3f& accumulate)
        {
            // anything that accumulates (1.f) should be reset in the callback to (0.f)
            mResetAxes.x() = accumulate.x() != 0.f ? 0.f : 1.f;
            mResetAxes.y() = accumulate.y() != 0.f ? 0.f : 1.f;
            mResetAxes.z() = accumulate.z() != 0.f ? 0.f : 1.f;
        }

    private:
        osg::Vec3f mResetAxes;
    };

    Animation::Animation(
        const MWWorld::Ptr& ptr, osg::ref_ptr<osg::Group> parentNode, Resource::ResourceSystem* resourceSystem)
        : mInsert(std::move(parentNode))
        , mSkeleton(nullptr)
        , mNodeMapCreated(false)
        , mPtr(ptr)
        , mResourceSystem(resourceSystem)
        , mAccumulate(1.f, 1.f, 0.f)
        , mTextKeyListener(nullptr)
        , mHeadYawRadians(0.f)
        , mHeadPitchRadians(0.f)
        , mUpperBodyYawRadians(0.f)
        , mLegsYawRadians(0.f)
        , mBodyPitchRadians(0.f)
        , mHasMagicEffects(false)
        , mAlpha(1.f)
        , mActorFade(1.f)
        , mPlayScriptedOnly(false)
        , mRequiresBoneMap(false)
    {
        for (size_t i = 0; i < sNumBlendMasks; i++)
            mAnimationTimePtr[i] = std::make_shared<AnimationTime>();

        mLightListCallback = new SceneUtil::LightListCallback;
    }

    Animation::~Animation()
    {
        removeStuckProjectiles();
        removeFromSceneImpl();
    }

    void Animation::setActive(int active)
    {
        mRequestedActive = active;
        if (mSkeleton)
        {
            const bool forceActive = active > 0
                && (mRagdollRecoveryProgress || (mRagdollPose && !mRagdollAsleep && requiresActiveRagdollBounds()));
            mSkeleton->setActive(forceActive
                ? SceneUtil::Skeleton::Active
                : (mRagdollPose && mRagdollAsleep ? SceneUtil::Skeleton::Inactive
                                                  : static_cast<SceneUtil::Skeleton::ActiveType>(active)));
        }
    }

    void Animation::setRagdollSleeping(bool sleeping)
    {
        if (!sleeping)
        {
            mRagdollSleepFrames = 0;
            mSnapshotRetryDelay = 0;
            if (hasCorpseRegistration() && mCorpseBatcher)
                mCorpseBatcher->unbake(mPtr.mRef);
            if (mRagdollAsleep)
            {
                mRagdollAsleep = false;
                if (mSkeleton)
                    mSkeleton->bumpPoseVersion();
                setActive(mRequestedActive);
            }
            return;
        }
        if (!mRagdollPose)
            return;
        if (mRagdollAsleep)
        {
            if (mSnapshotRetryDelay)
            {
                --mSnapshotRetryDelay;
                return;
            }
            // Retry batching periodically once a corpse that slept off-screen has been skinned
            // or when registration was deferred by the per-frame CorpseBatcher budget.
            if (!hasCorpseRegistration() && (++mRagdollSleepFrames & 1u) == 0 && mCorpseBatcher
                && mPtr.getRefData().getBaseNode() && mPtr.getRefData().getBaseNode()->getNodeMask() != 0)
                mCorpseBatcher->registerSleeping(mPtr, this);
            return;
        }
        if (++mRagdollSleepFrames >= 3)
        {
            mRagdollAsleep = true;
            if (mSkeleton)
                mSkeleton->setActive(SceneUtil::Skeleton::Inactive);
            if (mCorpseBatcher)
                mCorpseBatcher->registerSleeping(mPtr, this);
        }
    }

    void Animation::updatePtr(const MWWorld::Ptr& ptr)
    {
        mPtr = ptr;
    }

    void Animation::setAccumulation(const osg::Vec3f& accum)
    {
        mAccumulate = accum;

        if (mResetAccumRootCallback)
            mResetAccumRootCallback->setAccumulate(mAccumulate);
    }

    // controllerName is used for Collada animated deforming models
    size_t Animation::detectBlendMask(const osg::Node* node, const std::string& controllerName) const
    {
        static const std::string_view sBlendMaskRoots[sNumBlendMasks] = {
            "", /* Lower body / character root */
            "Bip01 Spine1", /* Torso */
            "Bip01 L Clavicle", /* Left arm */
            "Bip01 R Clavicle", /* Right arm */
        };

        while (node != mObjectRoot)
        {
            const std::string& name = node->getName();
            for (size_t i = 1; i < sNumBlendMasks; i++)
            {
                if (name == sBlendMaskRoots[i] || controllerName == sBlendMaskRoots[i])
                    return i;
            }

            assert(node->getNumParents() > 0);

            node = node->getParent(0);
        }

        return 0;
    }

    const SceneUtil::TextKeyMap& Animation::AnimSource::getTextKeys() const
    {
        return mKeyframes->mTextKeys;
    }

    std::pair<float, float> Animation::getLoopRange(const AnimState& state) const
    {
        float loopStart = state.mStartTime;
        float loopStop = state.mStopTime;
        if (state.mSource)
        {
            const auto& keys = state.mSource->getTextKeys();
            for (auto it = keys.lowerBound(state.mStartTime); it != keys.end() && it->first <= state.mStopTime; ++it)
            {
                const auto& [time, text] = *it;
                if (equalsParts(text, state.mGroupname, ": loop start"))
                    loopStart = time;
                else if (equalsParts(text, state.mGroupname, ": loop stop"))
                    loopStop = time;
            }
        }
        if (loopStop < loopStart)
            return { state.mStartTime, state.mStopTime };
        return { loopStart, loopStop };
    }

    void Animation::loadAdditionalAnimations(VFS::Path::NormalizedView model, const std::string& baseModel)
    {
        constexpr VFS::Path::NormalizedView meshes("meshes/");
        if (!model.value().starts_with(meshes.value()))
            return;

        std::string path(model.value());

        constexpr VFS::Path::NormalizedView animations("animations/");
        path.replace(0, meshes.value().size(), animations.value());

        const std::string::size_type extensionStart = path.find_last_of(VFS::Path::extensionSeparator);
        if (extensionStart == std::string::npos)
            return;

        path.replace(extensionStart, path.size() - extensionStart, "/");

        AnimSourceBatch batch;
        constexpr VFS::Path::ExtensionView kf("kf");
        const bool prepareNpc = isImportedNpcAnimation(path) && !mCreatureMelee && mPtr.getClass().isNpc()
            && mPtr != MWBase::Environment::get().getWorld()->getPlayerPtr();
        std::vector<NpcAnimationClip> clips;
        for (const VFS::Path::Normalized& name : mResourceSystem->getVFS()->getRecursiveDirectoryIterator(path))
        {
            if (name.extension() != kf || skipAdditionalAnimation(name))
                continue;
            if (prepareNpc)
                clips.push_back({ name, {}, {} });
            else
                addSingleAnimSource(name, baseModel, false, &batch);
        }
        if (clips.empty())
            return;

        loadNpcAnimationClips(*mResourceSystem, clips);
        for (auto& clip : clips)
        {
            batch.mPrepared = &clip;
            addSingleAnimSource(clip.mName, baseModel, false, &batch);
        }
    }

    void Animation::addAnimSource(std::string_view model, const std::string& baseModel)
    {
        constexpr VFS::Path::ExtensionView kf("kf");
        constexpr VFS::Path::ExtensionView nif("nif");

        VFS::Path::Normalized kfname(model);

        if (kfname.extension() == nif)
            kfname.changeExtension(kf);

        // The base and custom NPC skeleton KFs also defer non-root controllers.
        // Keep their binding separate from additional animation directories.
        AnimSourceBatch batch;
        addSingleAnimSource(kfname, baseModel, false, kfname.extension() == kf ? &batch : nullptr);

        if (Settings::game().mUseAdditionalAnimSources)
            loadAdditionalAnimations(kfname, baseModel);
    }

    void Animation::addCreatureSpecial(NpcAnimationClip& clip, const std::string& baseModel, uint8_t cap)
    {
        AnimSourceBatch batch;
        batch.mPrepared = &clip;
        batch.mCreatureSpecial = (clip.mName.filename().value() != "brutal_backstabbed.kf");
        if (addSingleAnimSource(clip.mName, baseModel, false, &batch))
            mCreatureSpecialCaps |= cap;
    }

    bool Animation::usesCreatureSpecials() const
    {
        if (mCreatureSpecialCaps == CreatureSpecial_None)
            return false;
        const auto& game = Settings::game();
        return game.mBrutalEnabled && game.mDarkMessiahNpcCombat
            && game.mUseAdditionalAnimSources && !game.mBrutalClassicNpcAnimations;
    }

    bool Animation::hasCreatureSpecialCap(uint8_t cap) const
    {
        return (mCreatureSpecialCaps & cap) != 0 && usesCreatureSpecials();
    }

    osg::MatrixTransform* Animation::getBoneTransform(std::string_view bone)
    {
        getNodeMap();
        std::lock_guard<std::mutex> lock(mNodeMapMutex);
        auto it = mNodeMap.find(bone);
        return it == mNodeMap.end() ? nullptr : it->second.get();
    }

    void Animation::useIdleShieldArm(const std::shared_ptr<AnimSource>& strikes)
    {
        if (!strikes)
            return;
        // Reuse the equipped shield's grip and strap, including all finger
        // tracks. Keep a separate clock so a jump or change of gait underneath
        // the strike cannot whip the shield through the attacking hand.
        for (auto it = mAnimSources.rbegin(); it != mAnimSources.rend(); ++it)
        {
            if (!(*it)->getTextKeys().hasGroupStart("idle1h") || (*it)->mBodySyncOnly)
                continue;
            const auto& arm = (*it)->mControllerMap[BoneGroup_LeftArm];
            if (!arm.contains("shield bone"))
                continue;
            const auto idle = std::make_shared<NullAnimationTime>();
            auto& target = strikes->mControllerMap[BoneGroup_LeftArm];
            target.clear();
            for (const auto& [name, track] : arm)
            {
                auto& pose = target[name];
                pose = osg::clone(track.get(), osg::CopyOp::SHALLOW_COPY);
                pose->setSource(idle);
            }
            return;
        }
    }

    std::shared_ptr<Animation::AnimSource> Animation::addSingleAnimSource(
        VFS::Path::NormalizedView kfname, const std::string& baseModel, bool bodySyncOnly, AnimSourceBatch* batch)
    {
        NpcAnimationClip* const prepared = batch ? batch->mPrepared : nullptr;
        if (!prepared && !mResourceSystem->getVFS()->exists(kfname))
            return nullptr;

        auto keyframes = prepared ? std::move(prepared->mKeyframes) : mResourceSystem->getKeyframeManager()->get(kfname);

        if (!keyframes || keyframes->mTextKeys.empty()
            || (!bodySyncOnly && keyframes->mKeyframeControllers.empty()))
            return nullptr;

        std::shared_ptr<AnimSource> animsrc = std::make_shared<AnimSource>();

        animsrc->mKeyframes = std::move(keyframes);
        animsrc->mBodySyncOnly = bodySyncOnly;
        const bool strikes = kfname.value().starts_with("animations/brutal_strikes/");

        const bool pairedNpc = kfname.value().starts_with("animations/brutal_paired/");
        const bool npc = !bodySyncOnly && !mPtr.isEmpty() && (mPtr.getClass().isNpc() || mCreatureMelee)
            && mPtr != MWBase::Environment::get().getWorld()->getPlayerPtr();
        const bool importedNpc = npc && isImportedNpcAnimation(kfname.value());
        AnimSourceBatch* const npcBatch = npc && !mCreatureMelee && !strikes ? batch : nullptr;
        const NodeMap& nodeMap = getNodeMap();
        const auto& controllerMap = animsrc->mKeyframes->mKeyframeControllers;
        // getVelocity can query either accumulation root before the clip plays.
        static constexpr std::array<std::string_view, 2> accumRootNames{ "bip01", "root bone" };
        const auto warnMissing = [&](const std::string& bone) {
            Log(Debug::Warning) << "Warning: addAnimSource: can't find bone '" << bone << "' in " << baseModel
                                << " (referenced by " << kfname << ")";
        };
        if (npcBatch)
        {
            // Bind once per distinct layout on this skeleton. A matching layout
            // shares names and masks only, never keyframes or controller state.
            const auto& key = animsrc->mKeyframes->mControllerLayout;
            std::shared_ptr<const AnimSourceBatch::Layout> standalone;
            auto& layout = key.empty() ? standalone : npcBatch->mLayouts[key];
            if (!layout)
            {
                auto bindings = std::make_shared<AnimSourceBatch::Layout>();
                bindings->mTracks.reserve(controllerMap.size());
                for (const auto& [name, controller] : controllerMap)
                {
                    auto bone = Misc::StringUtils::lowerCase(name);
                    const auto found = nodeMap.find(bone);
                    size_t mask = sNumBlendMasks;
                    if (found == nodeMap.end())
                        bindings->mMissing.push_back(bone);
                    else
                    {
                        mask = detectBlendMask(found->second, controller->getName());
                        if (std::ranges::find(accumRootNames, bone) != accumRootNames.end())
                        {
                            bindings->mRoots.push_back({ name, mask });
                            mask = sNumBlendMasks;
                        }
                    }
                    bindings->mTracks.push_back({ std::move(bone), mask });
                }
                layout = std::move(bindings);
            }
            for (const auto& bone : layout->mMissing)
                warnMissing(bone);
            animsrc->mPendingTracks = layout;
            // Velocity queries may run before the first playback.
            for (const auto& root : layout->mRoots)
                animsrc->bindTrack(
                    *this, *controllerMap.find(root.mBone), Misc::StringUtils::lowerCase(root.mBone), root.mMask);
        }
        else if (!bodySyncOnly)
        {
            for (const auto& track : controllerMap)
            {
                const auto& [name, controller] = track;
                const std::string bonename = Misc::StringUtils::lowerCase(name);
                if (strikes && bonename == "brutal attack view")
                {
                    // The view track is sampled by the camera mixer. It must not turn a bone,
                    // steer the actor or add the Blender preview camera's translation to movement.
                    animsrc->mAttackView = dynamic_cast<const NifOsg::KeyframeController*>(controller.get());
                    continue;
                }
                const auto found = nodeMap.find(bonename);
                if (found == nodeMap.end())
                {
                    warnMissing(bonename);
                    continue;
                }
                animsrc->bindTrack(*this, track, bonename, detectBlendMask(found->second, controller->getName()));
            }
        }

        mAnimSources.push_back(animsrc);

        mSupportedDirections.clear();
        const bool special = batch && batch->mCreatureSpecial;
        if (special)
        {
            const auto& groups = animsrc->getTextKeys().getGroups();
            mNpcMeleeGroups.insert(groups.begin(), groups.end());
        }
        else if (!pairedNpc && !(mCreatureMelee && kfname.value().starts_with("animations/brutal_npc/")))
            for (const std::string& group : mAnimSources.back()->getTextKeys().getGroups())
                mSupportedAnimations.insert(group);

        if (bodySyncOnly)
            return animsrc;

        // Registering more KFs does not attach nodes or callbacks to this skeleton.
        if (!npcBatch || !npcBatch->mAssignedSources)
        {
            SceneUtil::AssignControllerSourcesVisitor assignVisitor(mAnimationTimePtr[0]);
            mObjectRoot->accept(assignVisitor);
            if (npcBatch)
                npcBatch->mAssignedSources = true;
        }

        // Determine the movement accumulation bone if necessary
        if (!mAccumRoot)
        {
            // Priority matters! bip01 is preferred.
            NodeMap::const_iterator found = nodeMap.end();
            for (const std::string_view& name : accumRootNames)
            {
                found = nodeMap.find(name);
                if (found == nodeMap.end())
                    continue;
                for (SceneUtil::KeyframeHolder::KeyframeControllerMap::const_iterator it = controllerMap.begin();
                     it != controllerMap.end(); ++it)
                {
                    if (Misc::StringUtils::ciEqual(it->first, name))
                    {
                        mAccumRoot = found->second;
                        break;
                    }
                }
                if (mAccumRoot)
                    break;
            }
        }

        // This private NPC import opts into its own authored transition rules.
        // Do not enable global vanilla/player smoothing or inherit global rules.
        animsrc->mCreatureMeleeSource = special || (importedNpc && mCreatureMelee);
        const auto filename = kfname.filename().value();
        animsrc->mNpcCombatWalk = importedNpc && filename.starts_with("walk");
        animsrc->mNpcHumanGait = importedNpc && (filename.starts_with("walk") || filename.starts_with("run"))
            && (pairedNpc ? kfname.value().find("/human/") != std::string_view::npos : filename.ends_with("1h.kf"));
        animsrc->mNpcPairedReaction = pairedNpc
            && (filename.starts_with("hit") || filename.starts_with("brutal_hit")
                || filename.starts_with("brutal_push_") || filename.starts_with("brutal_parrybroken"));
        animsrc->mBrutalWounded = kfname.value().starts_with("animations/brutal_npc_wounded/")
            || (pairedNpc && kfname.value().find("/wounded/") != std::string_view::npos);
        if (animsrc->mNpcCombatWalk || animsrc->mNpcHumanGait)
        {
            for (std::string_view group : animsrc->getTextKeys().getGroups())
            {
                if (!group.starts_with("walk") && !group.starts_with("run"))
                    continue;
                std::array<float, 4> bounds{ -1.f, -1.f, -1.f, -1.f };
                std::array<float, 2> contacts{ -1.f, -1.f };
                bool duplicate = false;
                const auto assign = [&](float& field, float time) {
                    duplicate |= field >= 0.f;
                    field = time;
                };
                for (const auto& [time, key] : animsrc->getTextKeys())
                {
                    if (equalsParts(key, group, ": start")) assign(bounds[0], time);
                    else if (equalsParts(key, group, ": loop start")) assign(bounds[1], time);
                    else if (equalsParts(key, group, ": loop stop")) assign(bounds[2], time);
                    else if (equalsParts(key, group, ": stop")) assign(bounds[3], time);
                }
                if (duplicate || std::abs(bounds[0]) > .0001f || std::abs(bounds[1]) > .0001f
                    || bounds[2] <= 0.f || std::abs(bounds[2] - bounds[3]) > .0001f)
                    continue;
                for (const auto& [time, key] : animsrc->getTextKeys())
                {
                    if (time < bounds[0] || time >= bounds[3])
                        continue;
                    if (key == "soundgen: left") assign(contacts[0], time / bounds[3]);
                    else if (key == "soundgen: right") assign(contacts[1], time / bounds[3]);
                }
                if (!duplicate && contacts[0] >= 0.f && contacts[1] >= 0.f
                    && std::abs(contacts[0] - contacts[1]) > .01f)
                    animsrc->mCombatGaitPhases.emplace(group, contacts);
            }
        }
        // Weapon families opt only their first-person arm tracks into local
        // source fade rules. Never turn on global smoothing for their camera,
        // root, classic animations or other actors.
        const bool polearm = kfname.value().starts_with("animations/brutal_fp_staff/") || kfname.value().starts_with("animations/brutal_fp_spear/");
        const bool paired = (strikes && filename != "shortblade.kf")
            || kfname.value().starts_with("animations/brutal_fp_paired/")
            || kfname.value().starts_with("animations/brutal_fp_paired_blunt/");
        MWBase::World* const world = MWBase::Environment::get().getWorld();
        const bool importedFamily = world != nullptr && !mPtr.isEmpty() && mPtr == world->getPlayerPtr()
            && (kfname.value().starts_with("animations/brutal_fp/")
                || kfname.value().starts_with("animations/brutal_fp_shield/")
                || polearm
                || strikes
                || paired
                || kfname.value().starts_with("animations/brutal_fp_bow/")
                || kfname.value().starts_with("animations/brutal_fp_thrown/")
                || kfname.value().starts_with("animations/brutal_fp_dagger/"));
        animsrc->mImportedFamilyArms = importedFamily;
        animsrc->mImportedFarArms = importedFamily
            && (polearm || kfname.value().starts_with("animations/brutal_fp_dagger/"));
        animsrc->mImportedDaggerArms = importedFamily && kfname.value().starts_with("animations/brutal_fp_dagger/");
        animsrc->mImportedPairedArms = paired;
        animsrc->mRemapWeaponTime = kfname.value().starts_with("animations/brutal_fp_bow/")
            || kfname.value().starts_with("animations/brutal_npc_bow/")
            || kfname.value().starts_with("animations/brutal_npc_bow_orc/")
            || kfname.value() == "animations/brutal_fp_thrown/throwweapon.kf"
            || kfname.value() == "animations/brutal_npc/throwweapon.kf"
            || kfname.value() == "animations/brutal_npc/crossbow.kf";
        if (prepared)
        {
            animsrc->mAnimBlendRules = std::move(prepared->mRules);
            animsrc->mImportedNpcBlending = animsrc->mAnimBlendRules != nullptr;
        }
        else if (Settings::game().mSmoothAnimTransitions || importedNpc || importedFamily)
        {
            constexpr VFS::Path::ExtensionView yaml("yaml");

            // Note, even if the actual config is .json - we should send a .yaml path to AnimBlendRulesManager, the
            // manager will check for .json if it will not find a specified .yaml file.
            VFS::Path::Normalized blendConfigPath(kfname);
            blendConfigPath.changeExtension(yaml);

            // globalBlendConfigPath is only used with actors! Objects have no default blending.
            constexpr VFS::Path::NormalizedView globalBlendConfigPath("animations/animation-config.yaml");

            std::shared_ptr<const SceneUtil::AnimBlendRules> blendRules;
            if (importedNpc || importedFamily)
            {
                blendRules = mResourceSystem->getAnimBlendRulesManager()->getRules(blendConfigPath, blendConfigPath);
                animsrc->mImportedNpcBlending = importedNpc && blendRules != nullptr;
            }
            else if (mPtr.getClass().isActor())
            {
                blendRules
                    = mResourceSystem->getAnimBlendRulesManager()->getRules(globalBlendConfigPath, blendConfigPath);
                if (blendRules == nullptr)
                    Log(Debug::Warning) << "Unable to find animation blending rules: '" << blendConfigPath << "' or '"
                                        << globalBlendConfigPath << "'";
            }
            else
            {
                blendRules = mResourceSystem->getAnimBlendRulesManager()->getRules(blendConfigPath, blendConfigPath);
            }

            // At this point blendRules will either be nullptr or an AnimBlendRules instance with > 0 rules inside.
            animsrc->mAnimBlendRules = std::move(blendRules);
        }

        return animsrc;
    }

    void Animation::appendKeyframes(KeyframeList& out) const
    {
        out.reserve(out.size() + mAnimSources.size());
        for (const auto& source : mAnimSources)
            out.push_back(source->mKeyframes);
    }

    void Animation::clearAnimSources()
    {
        mStates.clear();
        std::vector<osg::ref_ptr<osg::MatrixTransform>> nodes;
        {
            std::lock_guard<std::mutex> lock(mNodeMapMutex);
            nodes.reserve(mNodeMap.size());
            for (const auto& [name, node] : mNodeMap)
                if (node)
                    nodes.push_back(node);
        }
        for (const auto& node : nodes)
        {
            osg::UserDataContainer* data = node->getUserDataContainer();
            if (!data)
                continue;
            for (unsigned int i = data->getNumUserObjects(); i-- > 0;)
                if (dynamic_cast<DaggerItemState*>(data->getUserObject(i)))
                    data->removeUserObject(i);
        }

        for (size_t i = 0; i < sNumBlendMasks; i++)
            mAnimationTimePtr[i]->setTimePtr(std::shared_ptr<float>());

        mAccumCtrl = nullptr;

        mCreatureSpecialCaps = CreatureSpecial_None;
        mSupportedAnimations.clear();
        mSupportedDirections.clear();
        mAnimSources.clear();
        mNpcPairedFamily.clear();
        mNpcWeaponTip = mNpcWeaponButt = 0.f;
        mNpcMeleeGroups.clear();
        mGroupTimeMaps.clear();

        mAnimVelocities.clear();
    }

    void Animation::selectNpcMeleeFamily(std::string_view family, const std::string& model)
    {
        // One-handed NPC clips normally belong to the base animation set.
        // On a creature they are an optional layer, just like a paired set.
        const bool creatureOneHanded = mCreatureMelee && family.empty();
        if (family == mNpcPairedFamily && (!family.empty() || creatureOneHanded == !mNpcMeleeGroups.empty()))
            return;
        mNpcPairedFamily.clear();
        mNpcWeaponTip = mNpcWeaponButt = 0.f;
        mNpcMeleeGroups.clear();
        mAnimVelocities.clear();
        mSupportedDirections.clear();
        if (family.empty() && !creatureOneHanded)
            return;

        // A disarm, pickup or spell switch can bring back the same weapon.
        // Never bind another copy of a previously loaded set.
        if (!creatureOneHanded && !std::ranges::any_of(mAnimSources, [family](const auto& source) {
                return source->mNpcPairedFamily == family;
            }))
        {
            const std::size_t first = mAnimSources.size();
            loadAdditionalAnimations(VFS::Path::toNormalized("meshes/brutal_paired/" + std::string(family) + ".nif"), model);
            if (first == mAnimSources.size())
                return;
            for (std::size_t i = first; i < mAnimSources.size(); ++i)
                mAnimSources[i]->mNpcPairedFamily = family;
        }
        mNpcPairedFamily = family;
        for (const auto& source : mAnimSources)
        {
            if (source->mNpcPairedFamily != family || (creatureOneHanded && !source->mCreatureMeleeSource))
                continue;
            const auto& groups = source->getTextKeys().getGroups();
            mNpcMeleeGroups.insert(groups.begin(), groups.end());
        }
    }

    bool Animation::sourceInUse(const AnimSource& source) const
    {
        // A creature can learn its one-handed set after the paired set.
        // Overlapping hit and attack names must not depend on load order.
        if (source.mCreatureMeleeSource && mCreatureSpecialCaps != CreatureSpecial_None)
            return usesCreatureSpecials();
        if (source.mCreatureMeleeSource && (!mCreatureMelee
                || source.mNpcPairedFamily.empty() != mNpcPairedFamily.empty()
                || mPtr.getClass().getCreatureStats(mPtr).getDrawState() != MWMechanics::DrawState::Weapon))
            return false;
        return (source.mNpcPairedFamily.empty() || source.mNpcPairedFamily == mNpcPairedFamily)
            // A carried weapon can remain equipped while the actor is
            // casting or unarmed. Keep those reactions free of its grip.
            && (!source.mNpcPairedReaction
                || mPtr.getClass().getCreatureStats(mPtr).getDrawState() == MWMechanics::DrawState::Weapon)
            && (!source.mNpcCombatWalk || mNpcCombatWalking || !source.mNpcPairedFamily.empty())
            && (!source.mBrutalWounded || mBrutalWounded);
    }

    bool Animation::setNpcCombatWalking(bool inCombat)
    {
        if (std::exchange(mNpcCombatWalking, inCombat) == inCombat)
            return false;
        if (!std::ranges::any_of(mAnimSources, [](const auto& source) { return source->mNpcCombatWalk; }))
            return false;
        mAnimVelocities.clear();
        return true;
    }

    bool Animation::setBrutalWounded(bool wounded)
    {
        if (wounded == mBrutalWounded)
            return false;
        mBrutalWounded = wounded;
        std::set<std::string, std::less<>> groups;
        for (const auto& source : mAnimSources)
            if (source->mBrutalWounded)
                for (const std::string& group : source->getTextKeys().getGroups())
                    groups.insert(group);
        if (groups.empty())
            return false;
        mAnimVelocities.clear();
        // Playing states keep the clip they started with: end those the wounded set redefines.
        for (auto state = mStates.begin(); state != mStates.end();)
        {
            if (groups.contains(state->first))
            {
                animationEnded(state->second);
                state = mStates.erase(state);
            }
            else
                ++state;
        }
        resetActiveGroups();
        return true;
    }

    bool Animation::hasAnimation(std::string_view anim) const
    {
        return mSupportedAnimations.contains(anim)
            || (mNpcMeleeGroups.contains(anim)
                && (mCreatureSpecialCaps != CreatureSpecial_None ? usesCreatureSpecials() : !mCreatureMelee
                    || mPtr.getClass().getCreatureStats(mPtr).getDrawState() == MWMechanics::DrawState::Weapon));
    }

    bool Animation::isLoopingAnimation(std::string_view group) const
    {
        // In Morrowind, a some animation groups are always considered looping, regardless
        // of loop start/stop keys.
        // To be match vanilla behavior we probably only need to check this list, but we don't
        // want to prevent modded animations with custom group names from looping either.
        static const std::unordered_set<std::string_view> loopingAnimations = { "walkforward", "walkback", "walkleft",
            "walkright", "walkforwardleft", "walkforwardright", "walkbackleft", "walkbackright", "swimwalkforward",
            "swimwalkback", "swimwalkleft", "swimwalkright", "runforward", "runback", "runleft", "runright",
            "runforwardleft", "runforwardright", "runbackleft", "runbackright", "swimrunforward", "swimrunback",
            "swimrunleft", "swimrunright", "sneakforward", "sneakback", "sneakleft", "sneakright", "sneakforwardleft",
            "sneakforwardright", "sneakbackleft", "sneakbackright", "brutal_sprint", "brutal_sprintforwardleft",
            "brutal_sprintforwardright", "brutal_idle_middle", "brutal_idle_leftfoot", "brutal_idle_rightfoot",
            "turnleft", "turnright", "swimturnleft", "swimturnright", "spellturnleft", "spellturnright", "torch",
            "idle", "idle2", "idle3", "idle4", "idle5", "idle6", "idle7", "idle8", "idle9", "idlesneak", "idlestorm",
            "idleswim", "jump", "inventoryhandtohand", "inventoryweapononehand", "inventoryweapontwohand",
            "inventoryweapontwowide" };
        static const std::vector<std::string_view> shortGroups = MWMechanics::getAllWeaponTypeShortGroups();

        if (getTextKeyTime(std::string(group) + ": loop start") >= 0)
            return true;

        // Most looping animations have variants for each weapon type shortgroup.
        // Just remove the shortgroup instead of enumerating all of the possible animation groupnames.
        // Make sure we pick the longest shortgroup so e.g. "bow" doesn't get picked over "crossbow"
        // when the shortgroup is crossbow.
        std::size_t suffixLength = 0;
        for (std::string_view suffix : shortGroups)
        {
            if (suffix.length() > suffixLength && group.ends_with(suffix))
            {
                suffixLength = suffix.length();
            }
        }
        group.remove_suffix(suffixLength);

        return loopingAnimations.count(group) > 0;
    }

    float Animation::getStartTime(const std::string& groupname) const
    {
        for (AnimSourceList::const_reverse_iterator iter(mAnimSources.rbegin()); iter != mAnimSources.rend(); ++iter)
        {
            if (!sourceInUse(**iter))
                continue;
            const SceneUtil::TextKeyMap& keys = (*iter)->getTextKeys();

            const auto found = keys.findGroupStart(groupname);
            if (found != keys.end())
                return found->first;
        }
        return -1.f;
    }

    bool Animation::activeSourceHasTextKey(std::string_view owner, std::string_view key) const
    {
        for (auto source = mAnimSources.rbegin(); source != mAnimSources.rend(); ++source)
        {
            if (!sourceInUse(**source))
                continue;
            const auto& keys = (*source)->getTextKeys();
            if (keys.hasPrefix(owner))
                return keys.hasPrefix(key);
        }
        return false;
    }

    std::optional<float> Animation::findTextKeyTime(std::string_view prefix) const
    {
        for (auto iter = mAnimSources.rbegin(); iter != mAnimSources.rend(); ++iter)
        {
            if (!sourceInUse(**iter))
                continue;
            if (const auto time = (*iter)->getTextKeys().firstTimeWithPrefix(prefix))
                return time;
        }
        return std::nullopt;
    }

    float Animation::getTextKeyTime(std::string_view textKey) const
    {
        return findTextKeyTime(textKey).value_or(-1.f);
    }

    float Animation::getTextKeyTime(std::string_view group, std::string_view action) const
    {
        std::string prefix;
        prefix.reserve(group.size() + 2 + action.size());
        prefix.append(group).append(": ").append(action);
        return getTextKeyTime(prefix);
    }

    float Animation::getNpcStrideStart(std::string_view from, std::string_view to) const
    {
        const auto playing = mStates.find(from);
        if (playing == mStates.end())
            return 0.f;
        const auto& oldSource = *playing->second.mSource;
        const float phase = std::clamp(playing->second.getCompletion(), 0.f, 1.f);
        const auto oldCycle = oldSource.mCombatGaitPhases.find(from);
        const bool paired = !oldSource.mNpcPairedFamily.empty() && from != to;
        if (!paired && oldCycle == oldSource.mCombatGaitPhases.end())
            return 0.f;
        const auto start = [&](const AnimSource& next) {
            // The import matches the hock and toe trajectories of the native
            // beast cycles. A mirrored phase still plays forward. Only the
            // selected destination clip can supply its transition markers.
            if (paired && oldSource.mNpcPairedFamily == next.mNpcPairedFamily)
            {
                constexpr std::string_view match = ": match ", mirror = ": mirror ";
                float pivot = -1.f, end = 0.f, direction = 1.f;
                for (const auto& [time, key] : next.getTextKeys())
                {
                    if (!key.starts_with(to))
                        continue;
                    const auto action = std::string_view(key).substr(to.size());
                    if (action == ": loop stop")
                        end = time;
                    else if (action.starts_with(match) && action.substr(match.size()) == from)
                        pivot = time;
                    else if (action.starts_with(mirror) && action.substr(mirror.size()) == from)
                    {
                        pivot = time;
                        direction = -1.f;
                    }
                }
                if (pivot >= 0.f && pivot < end)
                    return std::fmod(1.f + pivot / end + direction * phase, 1.f);
            }
            const auto nextCycle = next.mCombatGaitPhases.find(to);
            // Human guard walks and runs lead with the same leg. Their
            // sound cues have different timing, but their passing poses
            // line up. Restarting at zero on every AI speed change skips
            // the rest of the planted step. Beast tracks use the map above.
            const bool changePace = from.starts_with("walk") != to.starts_with("walk")
                && oldSource.mNpcHumanGait && next.mNpcHumanGait
                && oldSource.mNpcPairedFamily == next.mNpcPairedFamily;
            if (oldCycle != oldSource.mCombatGaitPhases.end() && oldSource.mBrutalWounded == next.mBrutalWounded
                && nextCycle != next.mCombatGaitPhases.end()
                && (changePace || (std::abs(oldCycle->second[0] - nextCycle->second[0]) < .001f
                    && std::abs(oldCycle->second[1] - nextCycle->second[1]) < .001f)))
                return phase;
            return 0.f;
        };
        // The caller removes the outgoing movement before play(). A same-name
        // forced refresh can therefore select a different source/family.
        if (const auto existing = mStates.find(to); from != to && existing != mStates.end())
            return start(*existing->second.mSource);
        // Use the old playing source, even if its healthy/wounded family has
        // just become unavailable, and select the next exactly as play() does.
        for (auto it = mAnimSources.rbegin(); it != mAnimSources.rend(); ++it)
        {
            if (!sourceInUse(**it) || !(*it)->getTextKeys().hasGroupStart(to))
                continue;
            AnimState candidate;
            if (!reset(candidate, (*it)->getTextKeys(), to, "start", "stop", 0.f, true))
                continue;
            return start(**it);
        }
        return 0.f;
    }

    void Animation::getTextKeyMaps(std::vector<const SceneUtil::TextKeyMap*>& out) const
    {
        for (const auto& source : mAnimSources)
            out.push_back(&source->getTextKeys());
    }

    void Animation::handleTextKey(AnimState& state, std::string_view groupname,
        SceneUtil::TextKeyMap::ConstIterator key, const SceneUtil::TextKeyMap& map)
    {
        std::string_view evt = key->second;

        if (evt.starts_with(groupname) && evt.substr(groupname.size()).starts_with(": "))
        {
            size_t off = groupname.size() + 2;
            // The grab tracks have a single reach followed by a looping
            // hold. Keep one controller (and its fitted grip) across the join.
            if (evt.substr(off) == "loop start"
                || (evt.substr(off) == "hold start" && groupname.starts_with("brutal_grab_")
                    && state.mStartKey == "pickup start" && state.mStopKey == "hold stop"))
                state.mLoopStartTime = key->first;
            else if (evt.substr(off) == "loop stop")
                state.mLoopStopTime = key->first;
        }

        try
        {
            if (mTextKeyListener != nullptr)
                mTextKeyListener->handleTextKey(groupname, key, map);
        }
        catch (std::exception& e)
        {
            Log(Debug::Error) << "Error handling text key " << evt << ": " << e.what();
        }
    }

    bool Animation::handleTextKeys(AnimState& state, SceneUtil::TextKeyMap::ConstIterator& key)
    {
        const auto& keys = state.mSource->getTextKeys();
        if (key == keys.end() || key->first > state.getTime())
            return true;

        // A hit can break a weapon and rebuild the viewmodel inside the listener.
        // Keep the key data alive and stop processing if playback was replaced.
        const auto source = state.mSource;
        const auto clock = state.mTime;
        const std::string group = state.mGroupname;
        do
        {
            handleTextKey(state, group, key, source->getTextKeys());
            const auto current = mStates.find(group);
            if (current == mStates.end() || current->second.mTime != clock)
                return false;
            ++key;
        } while (key != keys.end() && key->first <= state.getTime());

        return true;
    }

    void Animation::play(std::string_view groupname, const AnimPriority& priority, int blendMask, bool autodisable,
        float speedmult, std::string_view start, std::string_view stop, float startpoint, uint32_t loops,
        bool loopfallback)
    {
        if (mRagdollPose || !mObjectRoot || mAnimSources.empty())
            return;
        if (!std::isfinite(speedmult) || speedmult < 0.f || !std::isfinite(startpoint))
            return;

        if (!groupname.empty() && !groupname.starts_with("brutal_clinch") && !mPtr.isEmpty()
            && mPtr.getClass().isActor())
        {
            const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
            // A Lua action may have been queued before the parry. The relation
            // claims the pose immediately, including the deferred entry frame.
            if ((stats.inPairedAnimation() || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty())
                && groupname != "brutal_npc_grab" && groupname != "brutal_player_held")
                return;
        }

        if (groupname.empty())
        {
            resetActiveGroups();
            return;
        }

        AnimStateMap::iterator foundstateiter = mStates.find(groupname);
        if (foundstateiter != mStates.end())
        {
            foundstateiter->second.mPriority = priority;
        }

        AnimStateMap::iterator stateiter = mStates.begin();
        while (stateiter != mStates.end())
        {
            if (stateiter->second.mPriority == priority && stateiter->first != groupname)
            {
                animationEnded(stateiter->second);
                stateiter = mStates.erase(stateiter);
            }
            else
                ++stateiter;
        }

        if (foundstateiter != mStates.end())
        {
            resetActiveGroups();
            return;
        }

        /* Look in reverse; last-inserted source has priority. */
        AnimState state;
        const auto indexedGroup = groupname.substr(0, groupname.find(": "));
        AnimSourceList::reverse_iterator iter(mAnimSources.rbegin());
        for (; iter != mAnimSources.rend(); ++iter)
        {
            if (!sourceInUse(**iter))
                continue;
            const SceneUtil::TextKeyMap& textkeys = (*iter)->getTextKeys();
            if (textkeys.hasGroupStart(indexedGroup)
                && reset(state, textkeys, groupname, start, stop, startpoint, loopfallback))
            {
                state.mSource = *iter;
                state.mSpeedMult = speedmult;
                state.mLoopCount = loops;
                state.mPlaying = (state.getTime() < state.mStopTime);
                state.mPriority = priority;
                state.mBlendMask = blendMask;
                state.mAutoDisable = autodisable;
                state.mGroupname = groupname;
                state.mStartKey = start;
                state.mStopKey = stop;
                if (state.mSource->mImportedDaggerArms)
                {
                    auto& entries = state.mSource->mDaggerClockStarts;
                    std::erase_if(entries, [](const auto& entry) { return entry.first.expired(); });
                    entries.emplace(state.mTime, state.getTime());
                }
                AnimState& stored = mStates.insert_or_assign(std::string{ groupname }, std::move(state)).first->second;
                const auto clock = stored.mTime;
                const auto source = stored.mSource;

                if (stored.mPlaying)
                {
                    auto textkey = source->getTextKeys().lowerBound(stored.getTime());
                    if (!handleTextKeys(stored, textkey))
                        return;
                }

                const auto current = mStates.find(groupname);
                if (current == mStates.end() || current->second.mTime != clock)
                    return;
                AnimState& activeState = current->second;

                if (activeState.getTime() >= activeState.mLoopStopTime && activeState.mLoopCount > 0)
                {
                    activeState.mLoopCount--;
                    activeState.setTime(activeState.mLoopStartTime);
                    activeState.mEntryTime = activeState.mLoopStartTime;
                    activeState.mPlaying = true;
                    if (activeState.getTime() >= activeState.mLoopStopTime)
                        break;

                    auto textkey = source->getTextKeys().lowerBound(activeState.getTime());
                    if (!handleTextKeys(activeState, textkey))
                        return;
                }

                break;
            }
        }

        resetActiveGroups();
    }

    bool Animation::reset(AnimState& state, const SceneUtil::TextKeyMap& keys, std::string_view groupname,
        std::string_view start, std::string_view stop, float startpoint, bool loopfallback)
    {
        // Look for text keys in reverse. This normally wouldn't matter, but for some reason undeadwolf_2.nif has two
        // separate walkforward keys, and the last one is supposed to be used.
        auto groupend = keys.rbegin();
        for (; groupend != keys.rend(); ++groupend)
        {
            if (groupend->second.starts_with(groupname) && groupend->second.compare(groupname.size(), 2, ": ") == 0)
                break;
        }

        auto startkey = groupend;
        while (startkey != keys.rend() && !equalsParts(startkey->second, groupname, ": ", start))
            ++startkey;
        if (startkey == keys.rend() && start == "loop start")
        {
            startkey = groupend;
            while (startkey != keys.rend() && !equalsParts(startkey->second, groupname, ": start"))
                ++startkey;
        }
        if (startkey == keys.rend())
            return false;

        auto stopkey = groupend;
        std::size_t checkLength = groupname.size() + 2 + stop.size();
        const auto matchesStop = [&](std::string_view key) {
            // We have to ignore extra garbage at the end.
            // The Scrib's idle3 animation has "Idle3: Stop." instead of "Idle3: Stop".
            // Why, just why? :(
            if (!equalsParts(key.substr(0, checkLength), groupname, ": ", stop))
                return false;
            // But "hit" must not stop at "hit2": a whole word, not the start of a longer key.
            return key.size() <= checkLength || !std::isalnum(static_cast<unsigned char>(key[checkLength]));
        };
        while (stopkey != keys.rend() && !matchesStop(stopkey->second))
            ++stopkey;
        if (stopkey == keys.rend())
            return false;

        if (startkey->first > stopkey->first)
            return false;

        state.mStartTime = startkey->first;
        if (loopfallback)
        {
            state.mLoopStartTime = startkey->first;
            state.mLoopStopTime = stopkey->first;
        }
        else
        {
            state.mLoopStartTime = startkey->first;
            state.mLoopStopTime = std::numeric_limits<float>::max();
        }
        state.mStopTime = stopkey->first;

        state.setTime(state.mStartTime + ((state.mStopTime - state.mStartTime) * startpoint));
        state.mEntryTime = state.getTime();

        // mLoopStartTime and mLoopStopTime normally get assigned when encountering these keys while playing the
        // animation (see handleTextKey). But if startpoint is already past these keys, or start time is == stop time,
        // we need to assign them now.

        auto key = groupend;
        for (; key != startkey && key != keys.rend(); ++key)
        {
            if (key->first > state.getTime())
                continue;

            if (equalsParts(key->second, groupname, ": loop start"))
                state.mLoopStartTime = key->first;
            else if (equalsParts(key->second, groupname, ": loop stop"))
                state.mLoopStopTime = key->first;
        }

        return true;
    }

    // getBoneWorldMatrix, setBoneWorldMatrix and stopAllAnimations are
    // derived from sunspotdark/morrowind-modern-physics
    // (https://github.com/sunspotdark/morrowind-modern-physics, commit eb50a40), GPLv3.
    std::optional<osg::Matrixf> Animation::getBoneWorldMatrix(std::string_view bone) const
    {
        const auto found = getNodeMap().find(std::string(bone));
        if (found == getNodeMap().end())
            return std::nullopt;
        const osg::NodePathList paths = found->second->getParentalNodePaths();
        if (paths.empty())
            return std::nullopt;
        // Actors outside processing range have a masked scene root. OSG's
        // transform visitor skips that root, turning world poses into model
        // coordinates and corrupting ragdoll activation and saved poses.
        return SceneUtil::computeLocalToWorldUnmasked(paths.front());
    }

    std::optional<osg::Matrixf> Animation::tryGetBoneWorldMatrixReadOnly(std::string_view bone) const
    {
        if (!mNodeMapCreated.load(std::memory_order_acquire))
            return std::nullopt;
        std::lock_guard<std::mutex> lock(mNodeMapMutex);
        if (!mNodeMapCreated.load(std::memory_order_relaxed))
            return std::nullopt;
        const auto found = mNodeMap.find(std::string(bone));
        if (found == mNodeMap.end() || !found->second)
            return std::nullopt;
        std::array<const osg::Node*, 64> chain;
        std::size_t depth = 0;
        const osg::Node* cur = found->second.get();
        while (cur)
        {
            if (const osg::Camera* camera = cur->asCamera())
            {
                if (camera->getReferenceFrame() != osg::Transform::RELATIVE_RF || camera->getNumParents() == 0)
                    break;
            }
            if (depth >= chain.size())
            {
                const osg::NodePathList paths = found->second->getParentalNodePaths();
                if (paths.empty())
                    return std::nullopt;
                return SceneUtil::computeLocalToWorldUnmasked(paths.front());
            }
            chain[depth++] = cur;
            const unsigned parents = cur->getNumParents();
            if (parents == 0)
                break;
            if (parents > 1)
            {
                const osg::NodePathList paths = found->second->getParentalNodePaths();
                if (paths.empty())
                    return std::nullopt;
                return SceneUtil::computeLocalToWorldUnmasked(paths.front());
            }
            cur = cur->getParent(0);
        }
        osg::Matrix matrix;
        for (std::size_t i = depth; i > 0; --i)
            if (const osg::Transform* transform = chain[i - 1]->asTransform())
                transform->computeLocalToWorldMatrix(matrix, nullptr);
        return osg::Matrixf(matrix);
    }

    bool Animation::hasBoneController(std::string_view bone) const
    {
        const std::string lower = Misc::StringUtils::lowerCase(bone);
        for (const auto& src : mAnimSources)
        {
            if (!src)
                continue;
            if (src->mPendingTracks)
                for (const auto& pending : src->mPendingTracks->mTracks)
                    if (pending.mMask != sNumBlendMasks && pending.mBone == lower)
                        return true;
            for (const auto& arm : src->mControllerMap)
                if (arm.contains(lower))
                    return true;
        }
        return false;
    }

    std::optional<osg::Matrixf> Animation::sampleBoneInModelSpace(
        std::string_view group, std::string_view bone, float time) const
    {
        const auto state = mStates.find(group);
        const auto found = getNodeMap().find(std::string(bone));
        if (state == mStates.end() || found == getNodeMap().end())
            return std::nullopt;
        const auto paths = found->second->getParentalNodePaths(mObjectRoot);
        if (paths.empty())
            return std::nullopt;

        osg::Matrixf result;
        state->second.mSource->bindPendingTracks(*this);
        const auto& tracks = state->second.mSource->mControllerMap;
        for (const auto* node : paths.front())
        {
            const auto* transform = dynamic_cast<const NifOsg::MatrixTransform*>(node);
            if (!transform || node == mObjectRoot)
                continue;
            auto local = transform->getMatrix();
            for (const auto& arm : tracks)
            {
                const auto controller = arm.find(Misc::StringUtils::lowerCase(node->getName()));
                if (controller == arm.end())
                    continue;
                if (const auto* track = dynamic_cast<const NifOsg::KeyframeController*>(controller->second.get()))
                {
                    const auto key = track->sampleTransformation(time);
                    if (key.mRotation)
                    {
                        local.makeRotate(*key.mRotation);
                        const auto scale = key.mScale.value_or(transform->mScale);
                        local.preMultScale(osg::Vec3f(scale, scale, scale));
                    }
                    local.setTrans(key.mTranslation.value_or(transform->getMatrix().getTrans()));
                }
                break;
            }
            result.preMult(local);
        }
        return result;
    }

    void Animation::setBoneLocalMatrix(std::string_view bone, const osg::Matrixf& local)
    {
        const float* p = local.ptr();
        for (int i = 0; i < 16; ++i)
            if (!std::isfinite(p[i]))
                return;
        if (const auto found = getNodeMap().find(bone); found != getNodeMap().end())
        {
            setRagdollSleeping(false);
            found->second->setMatrix(local);
            if (mSkeleton)
                mSkeleton->bumpPoseVersion();
        }
    }

    namespace
    {
        inline bool isFiniteMatrix(const osg::Matrixf& m)
        {
            const float* p = m.ptr();
            for (int i = 0; i < 16; ++i)
                if (!std::isfinite(p[i]))
                    return false;
            return true;
        }

        inline bool isFiniteMatrix(const osg::Matrixd& m)
        {
            const double* p = m.ptr();
            for (int i = 0; i < 16; ++i)
                if (!std::isfinite(p[i]))
                    return false;
            return true;
        }

        inline bool invertRigidOrAffine(const osg::Matrixd& m, osg::Matrixd& out)
        {
            if (!isFiniteMatrix(m))
                return false;
            const double* p = m.ptr();
            if (std::abs(p[3]) <= 1e-6 && std::abs(p[7]) <= 1e-6 && std::abs(p[11]) <= 1e-6
                && std::abs(p[15] - 1.0) <= 1e-5)
            {
                const double s0 = p[0] * p[0] + p[1] * p[1] + p[2] * p[2];
                const double s1 = p[4] * p[4] + p[5] * p[5] + p[6] * p[6];
                const double s2 = p[8] * p[8] + p[9] * p[9] + p[10] * p[10];
                if (s0 > 1e-10)
                {
                    const double tol = s0 * 1e-4;
                    const double d01 = p[0] * p[4] + p[1] * p[5] + p[2] * p[6];
                    const double d02 = p[0] * p[8] + p[1] * p[9] + p[2] * p[10];
                    const double d12 = p[4] * p[8] + p[5] * p[9] + p[6] * p[10];
                    if (std::abs(s0 - s1) <= tol && std::abs(s0 - s2) <= tol && std::abs(d01) <= tol
                        && std::abs(d02) <= tol && std::abs(d12) <= tol)
                    {
                        const double invS = 1.0 / s0;
                        const double tx = p[12], ty = p[13], tz = p[14];
                        const double ix = -(tx * p[0] + ty * p[1] + tz * p[2]) * invS;
                        const double iy = -(tx * p[4] + ty * p[5] + tz * p[6]) * invS;
                        const double iz = -(tx * p[8] + ty * p[9] + tz * p[10]) * invS;
                        out.set(
                            p[0] * invS, p[4] * invS, p[8] * invS, 0.0,
                            p[1] * invS, p[5] * invS, p[9] * invS, 0.0,
                            p[2] * invS, p[6] * invS, p[10] * invS, 0.0,
                            ix, iy, iz, 1.0);
                        return isFiniteMatrix(out);
                    }
                }
            }
            return out.invert(m) && isFiniteMatrix(out);
        }
    }

    void Animation::setBoneWorldMatrix(std::string_view bone, const osg::Matrixf& world)
    {
        if (!isFiniteMatrix(world))
            return;
        setRagdollSleeping(false);
        const auto& nodes = getNodeMap();
        const auto found = nodes.find(bone);
        if (found == nodes.end())
            return;
        if (mSkeleton)
            mSkeleton->bumpPoseVersion();
        osg::Node* chain[32];
        std::size_t count = 0;
        for (osg::Node* p = found->second->getNumParents() ? found->second->getParent(0) : nullptr;
             p != nullptr; p = p->getNumParents() ? p->getParent(0) : nullptr)
        {
            if (const osg::Camera* camera = p->asCamera())
                if (camera->getReferenceFrame() != osg::Transform::RELATIVE_RF || camera->getNumParents() == 0)
                    break;
            if (count == std::size(chain))
            {
                osg::NodePathList paths = found->second->getParentalNodePaths();
                if (paths.empty())
                    return;
                osg::NodePath& toParent = paths.front();
                toParent.pop_back();
                osg::Matrixd invParent;
                if (!invertRigidOrAffine(osg::Matrixd(SceneUtil::computeLocalToWorldUnmasked(toParent)), invParent))
                    return;
                const osg::Matrixf local(osg::Matrixd(world) * invParent);
                if (isFiniteMatrix(local))
                    found->second->setMatrix(local);
                return;
            }
            chain[count++] = p;
        }
        osg::Matrixd parentWorld;
        for (std::size_t i = count; i-- > 0;)
            if (const osg::Transform* transform = chain[i]->asTransform())
                transform->computeLocalToWorldMatrix(parentWorld, nullptr);
        osg::Matrixd invParent;
        if (!invertRigidOrAffine(parentWorld, invParent))
            return;
        const osg::Matrixf local(osg::Matrixd(world) * invParent);
        if (isFiniteMatrix(local))
            found->second->setMatrix(local);
    }

    void Animation::setRagdollBoneWorldMatrices(const std::vector<std::pair<std::string, osg::Matrixf>>& poses)
    {
        if (poses.empty())
            return;
        if (mRagdollAsleep || hasCorpseRegistration())
            setRagdollSleeping(false);
        const unsigned int skelVer = mSkeleton ? mSkeleton->getStructureVersion() : 0;
        bool cacheValid = mRagdollBoneNodeCache.size() == poses.size()
            && mRagdollCacheStructureVersion == skelVer;
        if (cacheValid)
        {
            for (std::size_t i = 0; i < poses.size(); ++i)
            {
                const auto& e = mRagdollBoneNodeCache[i];
                if (e.name != poses[i].first || (e.hasNode && !e.node.valid()) || (e.hasParent && !e.parent.valid()))
                {
                    cacheValid = false;
                    break;
                }
            }
        }
        if (!cacheValid)
        {
            const auto& nodes = getNodeMap();
            mRagdollBoneNodeCache.clear();
            mRagdollBoneNodeCache.reserve(poses.size());
            for (std::size_t i = 0; i < poses.size(); ++i)
            {
                const auto& bone = poses[i].first;
                const auto found = nodes.find(bone);
                osg::MatrixTransform* node = found != nodes.end() ? found->second : nullptr;
                osg::Node* parent = (node && node->getNumParents()) ? node->getParent(0) : nullptr;
                int parentIdx = -1;
                if (parent)
                {
                    for (std::size_t j = i; j-- > 0;)
                    {
                        if (mRagdollBoneNodeCache[j].node.get() == parent)
                        {
                            parentIdx = static_cast<int>(j);
                            break;
                        }
                    }
                }
                mRagdollBoneNodeCache.push_back({ bone, node, parent, node != nullptr, parent != nullptr, parentIdx });
            }
            mRagdollCacheStructureVersion = skelVer;
        }
        if (mSkeleton)
            mSkeleton->bumpPoseVersion();

        // Poses arrive parent-first. Most bones reference an earlier ragdoll bone
        // directly via O(1) parentCacheIdx; only root/non-ragdoll ancestors use the
        // small stack cache to walk up to the scene root once per ragdoll.
        struct CachedWorld
        {
            const osg::Node* node;
            osg::Matrixd world;
        };
        CachedWorld worldCache[96];
        std::size_t cacheCount = 0;
        const auto findCached = [&](const osg::Node* n) -> const osg::Matrixd* {
            for (std::size_t i = cacheCount; i-- > 0;)
                if (worldCache[i].node == n)
                    return &worldCache[i].world;
            return nullptr;
        };
        const auto storeCached = [&](const osg::Node* n, const osg::Matrixd& m) {
            if (cacheCount < std::size(worldCache))
                worldCache[cacheCount++] = { n, m };
        };

        for (std::size_t idx = 0; idx < poses.size(); ++idx)
        {
            const auto& entry = mRagdollBoneNodeCache[idx];
            osg::ref_ptr<osg::MatrixTransform> nodeRef;
            if (!entry.node.lock(nodeRef))
                continue;
            osg::MatrixTransform* node = nodeRef.get();
            const osg::Matrixf& world = poses[idx].second;
            if (!isFiniteMatrix(world))
                continue;
            const osg::Matrixd worldD(world);
            osg::Matrixd parentWorld;
            osg::ref_ptr<osg::Node> parentRef;
            if (entry.parentCacheIdx >= 0)
            {
                const osg::Matrixf& parentPose = poses[static_cast<std::size_t>(entry.parentCacheIdx)].second;
                if (!isFiniteMatrix(parentPose))
                    continue;
                parentWorld = osg::Matrixd(parentPose);
            }
            else if (entry.parent.lock(parentRef))
            {
                osg::Node* parent = parentRef.get();
                if (const osg::Matrixd* cached = findCached(parent))
                {
                    parentWorld = *cached;
                }
                else
                {
                    osg::Node* chain[32];
                    std::size_t count = 0;
                    const osg::Matrixd* base = nullptr;
                    bool overflow = false;
                    for (osg::Node* p = parent; p != nullptr; p = p->getNumParents() ? p->getParent(0) : nullptr)
                    {
                        if (const osg::Matrixd* hit = findCached(p))
                        {
                            base = hit;
                            break;
                        }
                        if (const osg::Camera* camera = p->asCamera())
                            if (camera->getReferenceFrame() != osg::Transform::RELATIVE_RF || camera->getNumParents() == 0)
                                break;
                        if (count == std::size(chain))
                        {
                            overflow = true;
                            break;
                        }
                        chain[count++] = p;
                    }
                    if (overflow)
                    {
                        osg::NodePathList paths = node->getParentalNodePaths();
                        if (paths.empty())
                            continue;
                        osg::NodePath& toParent = paths.front();
                        toParent.pop_back();
                        parentWorld = osg::Matrixd(SceneUtil::computeLocalToWorldUnmasked(toParent));
                    }
                    else
                    {
                        osg::Matrixd acc = base ? *base : osg::Matrixd::identity();
                        for (std::size_t i = count; i-- > 0;)
                        {
                            if (const osg::Transform* transform = chain[i]->asTransform())
                                transform->computeLocalToWorldMatrix(acc, nullptr);
                            storeCached(chain[i], acc);
                        }
                        parentWorld = acc;
                    }
                }
            }
            osg::Matrixd invParent;
            if (!invertRigidOrAffine(parentWorld, invParent))
                continue;
            const osg::Matrixf local(worldD * invParent);
            if (!isFiniteMatrix(local))
                continue;
            if (local != osg::Matrixf(node->getMatrix()))
                node->setMatrix(local);
            storeCached(node, worldD);
        }
    }

    void Animation::stopAllAnimations()
    {
        mStates.clear();
        // Explicit teardown drops pose history; ordinary controller refreshes
        // may briefly have no states between disabling movement and replaying idle.
        if (!Settings::game().mSmoothAnimTransitions
            && mPtr == MWBase::Environment::get().getWorld()->getPlayerPtr())
        {
            mAnimBlendControllers.clear();
            mBoneAnimBlendControllers.clear();
        }
        resetActiveGroups();
    }

    namespace
    {
        void retainRagdollRecoveryTime(float progress, float& duration, float& extensionBudget)
        {
            if (progress <= 0.f || progress >= 1.f || extensionBudget <= 0.f)
                return;
            // A late new target still needs time to leave the displayed pose.
            // Preserve progress and spend only additional transition time. Repeated
            // group resets cannot extend one recovery by more than its budget.
            const float remainingFraction = 1.f - progress;
            if (remainingFraction <= 1e-3f)
                return;
            const float shortfall = .12f - duration * remainingFraction;
            if (shortfall <= 1e-6f)
                return; // A reset with no time advance must not spend rounding noise.
            const float extra = std::min(shortfall, extensionBudget);
            duration += extra / remainingFraction;
            extensionBudget -= extra;
        }

        class RagdollRecovery final : public osg::NodeCallback
        {
            osg::Matrixf mFrom,mFallback;
            std::shared_ptr<float> mProgress;
            bool mDriven=false;
            float mStartProgress = 0.f;
        public:
            RagdollRecovery(const osg::Matrixf& from, const osg::Matrixf& fallback, std::shared_ptr<float> progress)
                :mFrom(from),mFallback(fallback),mProgress(std::move(progress)) {}
            void setDriven(bool value) {mDriven=value;}
            void rebase(const osg::Matrixf& pose)
            {
                mFrom = pose;
                mStartProgress = *mProgress;
            }
            void finish(osg::MatrixTransform* node) {if (!mDriven) node->setMatrix(mFallback);}
            void operator()(osg::Node* node, osg::NodeVisitor* visitor) override
            {
                // Keyframe/rotation callbacks precede this appended callback.
                auto* transform=static_cast<osg::MatrixTransform*>(node);
                if (*mProgress<1.f)
                {
                    const osg::Matrixf target=mDriven?osg::Matrixf(transform->getMatrix()):mFallback;
                    if (!isFiniteMatrix(mFrom) || !isFiniteMatrix(target))
                    {
                        traverse(node,visitor);
                        return;
                    }
                    osg::Vec3f p0,s0,p1,s1;osg::Quat q0,q1,so0,so1;
                    mFrom.decompose(p0,q0,s0,so0);target.decompose(p1,q1,s1,so1);
                    osg::Matrixf invFromPose, invToPose;
                    if (!invFromPose.invert(osg::Matrixf::rotate(q0)*osg::Matrixf::translate(p0))
                        || !invToPose.invert(osg::Matrixf::rotate(q1)*osg::Matrixf::translate(p1)))
                    {
                        traverse(node,visitor);
                        return;
                    }
                    const auto fromStretch=mFrom*invFromPose;
                    const auto toStretch=target*invToPose;
                    const float w = std::clamp((*mProgress - mStartProgress)
                            / std::max(1.f - mStartProgress, 1e-6f), 0.f, 1.f);
                    osg::Quat q;q.slerp(w,q0,q1);
                    osg::Matrixf stretch;
                    for (int row=0;row<3;++row) for (int col=0;col<3;++col)
                        stretch(row,col)=fromStretch(row,col)*(1-w)+toStretch(row,col)*w;
                    const osg::Matrixf blended = stretch*osg::Matrixf::rotate(q)*osg::Matrixf::translate(p0*(1-w)+p1*w);
                    if (isFiniteMatrix(blended))
                        transform->setMatrix(blended);
                }
                traverse(node,visitor);
            }
        };
    }

    void Animation::beginRagdollPose()
    {
        restoreTransientPose();
        if (mRagdollPose)
            return;
        for (const auto& [node,callback]:mRagdollRecoveryControllers) node->removeUpdateCallback(callback);
        mRagdollRecoveryControllers.clear();mRagdollRecoveryProgress.reset();
        mRagdollRecoveryExtensionBudget = 0.f;
        mRagdollLocalPose.clear();
        for (const auto& [name, node] : getNodeMap())
            mRagdollLocalPose.emplace_back(node, node->getMatrix());
        mRagdollPose = true;
        *mRagdollActive = true;
        if (auto* pat = dynamic_cast<SceneUtil::PositionAttitudeTransform*>(mInsert.get()))
            pat->setRagdollPose(true);
        stopAllAnimations();

        // A creature can include an independently animated skeleton (for
        // example a rider). Its embedded NIF tracks survive stopAllAnimations
        // and would overwrite our world poses during OSG update traversal.
        // Leave visibility, particles and other non-transform callbacks alone.
        for (const auto& entry : mRagdollLocalPose)
        {
            auto* node = entry.first.get();
            for (auto* callback = node->getUpdateCallback(); callback;)
            {
                auto* next = callback->getNestedCallback();
                if (dynamic_cast<NifOsg::KeyframeController*>(callback))
                {
                    mRagdollEmbeddedControllers.emplace_back(node, callback);
                    node->removeUpdateCallback(callback);
                    callback->setNestedCallback(nullptr);
                }
                callback = next;
            }
        }
        mRagdollAsleep = false;
        mRagdollSleepFrames = 0;
        if (mSkeleton)
            mSkeleton->bumpPoseVersion();
        setActive(mRequestedActive);
    }

    void Animation::endRagdollPose(float recoveryDuration)
    {
        if (!mRagdollPose)
            return;
        setRagdollSleeping(false);
        ActiveControllersVector recovery;
        if (std::isfinite(recoveryDuration) && recoveryDuration > 0.f)
        {
            mRagdollRecoveryProgress=std::make_shared<float>(0.f);
            mRagdollRecoveryDuration=recoveryDuration;
            mRagdollRecoveryExtensionBudget = .15f;
            for (const auto& [node,local]:mRagdollLocalPose)
                recovery.emplace_back(node,new RagdollRecovery(node->getMatrix(),local,mRagdollRecoveryProgress));
        }
        // Raw matrix updates leave NIF mScale/mRotationScale untouched. Restore the
        // original matrices before allowing their component-based controllers back.
        for (const auto& [node, local] : mRagdollLocalPose)
            node->setMatrix(local);
        mRagdollLocalPose.clear();
        for (const auto& [node, controller] : mRagdollEmbeddedControllers)
            node->addUpdateCallback(controller);
        mRagdollEmbeddedControllers.clear();
        mRagdollPose = false;
        mRagdollAsleep = false;
        mRagdollSleepFrames = 0;
        *mRagdollActive = false;
        if (auto* pat = dynamic_cast<SceneUtil::PositionAttitudeTransform*>(mInsert.get()))
            pat->setRagdollPose(false);
        // RagdollRecovery owns the transition out of the physical pose; discard stale pre-ragdoll
        // blend state so smooth animation transitions do not blend through a standing idle frame.
        mAnimBlendControllers.clear();
        mBoneAnimBlendControllers.clear();
        mRagdollRecoveryControllers = std::move(recovery);
        resetActiveGroups();
        setActive(mRequestedActive);
        if (mSkeleton)
            mSkeleton->markDirty();
    }

    void Animation::setTextKeyListener(TextKeyListener* listener)
    {
        mTextKeyListener = listener;
    }

    const Animation::NodeMap& Animation::getNodeMap() const
    {
        if (!mNodeMapCreated.load(std::memory_order_acquire) && mObjectRoot)
        {
            std::lock_guard<std::mutex> lock(mNodeMapMutex);
            if (!mNodeMapCreated.load(std::memory_order_relaxed) && mObjectRoot)
            {
                // If the base of this animation is an osgAnimation, we should map the bones not matrix transforms
                if (mRequiresBoneMap)
                {
                    SceneUtil::NodeMapVisitorBoneOnly visitor(mNodeMap);
                    mObjectRoot->accept(visitor);
                }
                else
                {
                    SceneUtil::NodeMapVisitor visitor(mNodeMap);
                    mObjectRoot->accept(visitor);
                }
                mNodeMapCreated.store(true, std::memory_order_release);
            }
        }
        return mNodeMap;
    }

    namespace
    {
        std::shared_ptr<const SceneUtil::AnimBlendRules> primaryCrouchBlendRules(
            const std::shared_ptr<const SceneUtil::AnimBlendRules>& base, bool cameraAncestor,
            bool pairedSprintArms = false)
        {
            using Rule = SceneUtil::AnimBlendRules::BlendRule;
            std::shared_ptr<SceneUtil::AnimBlendRules> rules = base
                ? std::make_shared<SceneUtil::AnimBlendRules>(*base)
                : std::make_shared<SceneUtil::AnimBlendRules>();
            std::vector<Rule> overrides{
                {"idlesneak*", "", "*", "", .22f, "sineInOut", false},
                {"sneak*", "", "*", "", .22f, "sineInOut", false},
                {"*", "", "idlesneak*", "", .22f, "sineInOut", false},
                {"*", "", "sneak*", "", .22f, "sineInOut", false},
            };
            if (cameraAncestor)
                // Stock unarmed locomotion has no Camera track: its torso keys
                // move the inherited eye from the calibrated imported idle.
                // Fade those raw ancestors too, preserving the target framing.
                for (const auto* from : {"idle*", "walk*", "run*"})
                    for (const auto* to : {"idle*", "walk*", "run*"})
                        overrides.push_back({from, "", to, "", .22f, "sineInOut", false});
            else
            {
                overrides.push_back({"brutal_ground_finisher*", "", "*", "", .20f, "sineOut", false});
                overrides.push_back({"*", "", "brutal_impale_sword*", "", .14f, "sineInOut", false});
                overrides.push_back({"brutal_impale_sword*", "", "*", "", .22f, "sineOut", false});
                overrides.push_back({"*", "", "brutal_dagger_throw*", "", .12f, "sineInOut", false});
                overrides.push_back({"brutal_dagger_throw*", "", "*", "", .20f, "sineOut", false});
                // Imported bow locomotion clips were exported without individual YAML
                // fade rules, and vanilla crossbows / thrown idle have none when global
                // smoothing is off. Keep ranged locomotion, cancel, and equip/unequip
                // transitions smooth in both smooth modes without delaying shot release.
                for (const auto* group : { "idlebow", "walkforwardbow", "walkbackbow", "walkleftbow", "walkrightbow",
                         "runforwardbow", "runbackbow", "runleftbow", "runrightbow", "sneakforwardbow",
                         "sneakbackbow", "sneakleftbow", "sneakrightbow" })
                {
                    overrides.push_back({"*", "", group, "", .20f, "sineInOut", false});
                    overrides.push_back({"bowandarrow", "", group, "", .15f, "sineOut", false});
                }
                overrides.push_back({"*", "", "bowandarrow", "unequip start", .12f, "linear", false});
                overrides.push_back({"*", "", "idle1t", "", .18f, "sineInOut", false});
                overrides.push_back({"throwweapon", "", "idle1t", "", .15f, "sineOut", false});
                overrides.push_back({"*", "", "throwweapon", "unequip start", .12f, "linear", false});
                overrides.push_back({"*", "", "idlecrossbow", "", .15f, "sineOut", false});
                overrides.push_back({"*", "", "crossbow", "equip start", .12f, "sineOut", false});
                overrides.push_back({"*", "", "crossbow", "unequip start", .12f, "sineOut", false});
                overrides.push_back({"*", "", "crossbow", "shoot start", .10f, "sineOut", false});
            }
            if (pairedSprintArms)
            {
                // Blend the free arm back onto the grip when the player stops sprinting.
                overrides.push_back({"brutal_sprint*", "", "*", "", .22f, "sineInOut", false});
                overrides.push_back({"*", "", "brutal_sprint*", "", .22f, "sineInOut", false});
            }
            if (base)
            {
                // Grab and throw keep real-time speed during finisher slow motion; blend on clip clock
                // so global smooth animation transitions never turn a fade into a multi-second pause.
                for (const auto* grab : { "brutal_grab_solo", "brutal_grab_dual", "brutal_grab_weapon" })
                {
                    overrides.push_back({ "*", "", grab, "pickup start", .18f, "linear", true });
                    overrides.push_back({ "*", "", grab, "hold start", .18f, "linear", true });
                    overrides.push_back({ "*", "", grab, "raise start", .08f, "linear", true });
                    overrides.push_back({ "*", "", grab, "drop start", .12f, "linear", true });
                }
                for (const auto* thr : { "brutal_throw_solo", "brutal_throw_dual", "brutal_throw_weapon" })
                    overrides.push_back({ "*", "", thr, "start", .05f, "linear", true });
            }
            overrides.push_back({"", "", "*", "", 0.f, "linear", false});
            rules->addOverrideRules(SceneUtil::AnimBlendRules(overrides));
            return rules;
        }

        std::shared_ptr<const SceneUtil::AnimBlendRules> bodyCrouchBlendRules(
            const std::shared_ptr<const SceneUtil::AnimBlendRules>& base)
        {
            // Preserve an explicitly enabled global body transition policy. With
            // no base rule the blend controller already defaults to duration zero.
            // The first-person eye rides this torso, so a gait change (or a crouch blend
            // interrupted by one) must not snap it: locomotion changes fade like the crouch.
            std::shared_ptr<const SceneUtil::AnimBlendRules> crouch = primaryCrouchBlendRules(base, false);
            using Rule = SceneUtil::AnimBlendRules::BlendRule;
            std::vector<Rule> gait;
            for (const auto* from :
                { "idle*", "brutal_idle*", "brutal_turn*", "walk*", "run*", "sneak*", "brutal_sprint*" })
                for (const auto* to :
                    { "idle*", "brutal_idle*", "brutal_turn*", "walk*", "run*", "sneak*", "brutal_sprint*" })
                    gait.push_back({ from, "", to, "", .20f, "sineInOut", false });
            if (base)
            {
                // Kicks keep real-time speed during finisher slow motion. Their
                // visible legs must blend on that same clip clock: a .25-second
                // world-time fade otherwise outlasts the entire accelerated kick.
                for (const auto* kick : { "brutal_kick", "brutal_kick1h*" })
                {
                    gait.push_back({ "*", "", kick, "", .25f, "sineOut", true });
                    gait.push_back({ kick, "", "*", "", .20f, "sineInOut", false });
                }
            }
            std::shared_ptr<SceneUtil::AnimBlendRules> rules
                = std::make_shared<SceneUtil::AnimBlendRules>(*crouch);
            rules->addOverrideRules(SceneUtil::AnimBlendRules(gait));
            return rules;
        }

    }

    template <typename ControllerType>
    inline osg::Callback* Animation::handleBlendTransform(const osg::ref_ptr<osg::Node>& node,
        osg::ref_ptr<SceneUtil::KeyframeController> keyframeController,
        std::map<osg::ref_ptr<osg::Node>, osg::ref_ptr<ControllerType>>& blendControllers,
        const AnimBlendStateData& stateData, const std::shared_ptr<const SceneUtil::AnimBlendRules>& blendRules,
        const AnimState& active)
    {
        osg::ref_ptr<ControllerType> animController;
        if (blendControllers.contains(node))
        {
            animController = blendControllers.at(node);
            animController->setKeyframeTrack(keyframeController, stateData, blendRules);
        }
        else
        {
            animController = new ControllerType(keyframeController, stateData, blendRules);
            blendControllers.emplace(node, animController);

            if constexpr (std::is_same_v<ControllerType, BoneAnimBlendController>)
                assignBoneBlendCallbackRecursive(animController, node, true);
        }

        keyframeController->mTime = active.mTime;

        osg::Callback* asCallback = animController->getAsCallback();
        if constexpr (std::is_same_v<ControllerType, BoneAnimBlendController>)
        {
            // IMPORTANT: we must gather all transforms at point of change before next update
            // instead of at the root update callback because the root bone may require blending.
            if (animController->getBlendTrigger())
                animController->gatherRecursiveBoneTransforms(static_cast<osgAnimation::Bone*>(node.get()));

            // Register blend callback after the initial animation callback
            node->addUpdateCallback(asCallback);
            mActiveControllers.emplace_back(node, asCallback);

            return keyframeController->getAsCallback();
        }
        else
            return asCallback;
    }

    bool Animation::usesNpcCombatPoseHistory() const
    {
        if (usesCreatureSpecials())
            return mPtr.getRefData().getCustomData() && !mPtr.getClass().getCreatureStats(mPtr).isDead()
                && mPtr.getClass().getCreatureStats(mPtr).getDrawState() == MWMechanics::DrawState::Weapon;
        if (!mNpcCombatWalking || !Settings::game().mBrutalEnabled || !Settings::game().mDarkMessiahNpcCombat
            || mPtr.isEmpty() || mPtr == MWBase::Environment::get().getWorld()->getPlayerPtr()
            || (!mPtr.getClass().isNpc() && !mCreatureMelee) || !mPtr.getRefData().getCustomData()
            || mPtr.getClass().getCreatureStats(mPtr).isDead())
            return false;
        ESM::RefId weaponType;
        MWMechanics::getActiveWeapon(mPtr, &weaponType);
        return MWMechanics::isWeaponType(weaponType)
            && MWMechanics::getWeaponType(weaponType)->mWeaponClass == ESM::WeaponType::Melee
            && std::any_of(mAnimSources.begin(), mAnimSources.end(),
                [](const auto& source) { return source->mImportedNpcBlending; });
    }

    void Animation::resetActiveGroups()
    {
        if (mDeferActiveGroupReset)
        {
            mDeferredActiveGroupReset = true;
            return;
        }
        mDeferredActiveGroupReset = false;
        restoreTransientPose();
        if (mRagdollRecoveryProgress && !mRagdollRecoveryControllers.empty())
            retainRagdollRecoveryTime(*mRagdollRecoveryProgress,
                mRagdollRecoveryDuration, mRagdollRecoveryExtensionBudget);
        for (const auto& [node,callback]:mRagdollRecoveryControllers)
        {
            // A new hit/locomotion target must start from the displayed blend,
            // not re-evaluate the old physical start against a new target.
            if (mRagdollRecoveryProgress && *mRagdollRecoveryProgress > 0.f && *mRagdollRecoveryProgress < 1.f)
                dynamic_cast<RagdollRecovery*>(callback.get())->rebase(
                    static_cast<osg::MatrixTransform*>(node.get())->getMatrix());
            node->removeUpdateCallback(callback);
        }
        if (mRagdollPose)
            mStates.clear();
        // remove all previous external controllers from the scene graph
        const bool resetRotation = !mActiveControllers.empty() && !mRagdollPose && !mPtr.isEmpty()
            && (mPtr.getClass().isNpc() || mCreatureMelee)
            && mPtr != MWBase::Environment::get().getWorld()->getPlayerPtr();
        for (auto it = mActiveControllers.begin(); it != mActiveControllers.end(); ++it)
        {
            osg::Node* node = it->first;
            if (resetRotation && dynamic_cast<RotateController*>(it->second.get()))
                if (auto* nif = dynamic_cast<NifOsg::MatrixTransform*>(node))
                    // Do not leave the last procedural rotation behind when
                    // the next animation has no controller for this bone.
                    nif->setRotation(nif->mRotationScale);
            node->removeUpdateCallback(it->second);

            // Should be no longer needed with OSG 3.4
            it->second->setNestedCallback(nullptr);
        }

        mActiveControllers.clear();

        mAccumCtrl = nullptr;
        mHeadController = nullptr;
        mSpineController = nullptr;
        mRootController = nullptr;

        if (mRagdollPose && !Settings::game().mSmoothAnimTransitions
            && mPtr == MWBase::Environment::get().getWorld()->getPlayerPtr())
            mAnimBlendControllers.clear(); // ragdoll cannot leave a scoped arm group cached.

        if (mRagdollPose)
        {
            for (auto& time : mAnimationTimePtr)
                time->setTimePtr(std::shared_ptr<float>());
            return; // addControllers also attaches head/spine rotations: keep those suspended.
        }

        if (consumeSkipHeldGripBlend())
        {
            mAnimBlendControllers.clear();
            mBoneAnimBlendControllers.clear();
        }

        const bool npcCombatPoseHistory = usesNpcCombatPoseHistory();

        for (size_t blendMask = 0; blendMask < sNumBlendMasks; blendMask++)
        {
            AnimStateMap::const_iterator active = mStates.end();

            AnimStateMap::const_iterator state = mStates.begin();
            for (; state != mStates.end(); ++state)
            {
                if (!state->second.blendMaskContains(blendMask))
                    continue;
                if (state->second.mSource && state->second.mSource->mBodySyncOnly)
                    continue;

                if (active == mStates.end()
                    || active->second.mPriority[(BoneGroup)blendMask] < state->second.mPriority[(BoneGroup)blendMask])
                    active = state;
            }

            mAnimationTimePtr[blendMask]->setTimePtr(
                active == mStates.end() ? std::shared_ptr<float>() : active->second.mTime);

            // add external controllers for the AnimSource active in this blend mask
            if (active != mStates.end())
            {
                std::shared_ptr<AnimSource> animsrc = active->second.mSource;
                animsrc->bindPendingTracks(*this);
                AnimBlendStateData stateData
                    = { .mGroupname = active->second.mGroupname, .mStartKey = active->second.mStartKey,
                          .mStartTime = active->second.mEntryTime };
                // The guard's swing and follow-through are continuous in
                // the same track. A zero-duration arm release must not cut
                // short the legs' return from a moving or turning pose.
                if (blendMask == BoneGroup_LowerBody && animsrc->mImportedNpcBlending
                    && (stateData.mGroupname.starts_with("weapon") || stateData.mGroupname == "blunttwohand")
                    && (stateData.mStartKey.ends_with(" max attack") || stateData.mStartKey.ends_with(" follow start")))
                    stateData.mStartKey = stateData.mStartKey.substr(0, stateData.mStartKey.find(' ')) + " start";
                MWBase::World* const world = MWBase::Environment::get().getWorld();
                const bool player = world != nullptr && !mPtr.isEmpty() && mPtr == world->getPlayerPtr();
                const bool playerArm = player
                    && (blendMask == BoneGroup_LeftArm || blendMask == BoneGroup_RightArm);
                const bool slideArmState = isSlideArmBlendState(playerArm, blendMask, stateData.mGroupname,
                    playerArm && mPtr.getClass().getCreatureStats(mPtr).mBrutalSlideAttack);

                const bool clinchState = player
                    && (stateData.mGroupname.starts_with("brutal_clinch")
                        || mPtr.getClass().getCreatureStats(mPtr).mBrutalClinchActive
                        || mPtr.getClass().getCreatureStats(mPtr).mBrutalClinchBlendOut > 0.f);
                const bool clinchArmState = playerArm && clinchState;
                const bool playerHeldState = player && stateData.mGroupname == "brutal_player_held";
                bool exitingFamilyBounceTorso = false;
                if (player && blendMask == BoneGroup_Torso && animsrc->mImportedFamilyArms)
                {
                    if (const auto spine2 = getNodeMap().find("Bip01 Spine2"); spine2 != getNodeMap().end())
                        if (const auto ctrl = mAnimBlendControllers.find(spine2->second);
                            ctrl != mAnimBlendControllers.end())
                            exitingFamilyBounceTorso = ctrl->second->lastStartKey().starts_with("bounce")
                                || ctrl->second->isBlendingFromBounce();
                }
                const bool familyBounceTorso = player && blendMask == BoneGroup_Torso
                    && animsrc->mImportedFamilyArms
                    && (stateData.mStartKey.starts_with("bounce") || exitingFamilyBounceTorso);
                const bool familyArmState = (playerArm || familyBounceTorso) && animsrc->mImportedFamilyArms;
                // Keep the body callbacks even outside crouch so a return to standing
                // captures the last displayed pose instead of recreating a raw controller.
                const bool bodyCrouchState = useBodyCrouchTransitions();
                const bool primaryCrouchState = usePrimaryCrouchTransitions();
                // Stock fallback turns/idles must participate in the same pose
                // history as imported movement. Other stock actions update that
                // history as well. A short lower-body weapon fade also covers
                // returning from a turn to an already playing attack; arm poses
                // and attack clocks retain their timing.
                const bool npcFallbackHistory = npcCombatPoseHistory
                    && !Settings::game().mSmoothAnimTransitions && !animsrc->mImportedNpcBlending;
                const bool npcLocomotion = stateData.mGroupname.starts_with("walk")
                    || stateData.mGroupname.starts_with("run") || stateData.mGroupname.starts_with("turn")
                    || stateData.mGroupname.starts_with("idle") || stateData.mGroupname.starts_with("sneak");
                const bool npcAdaptiveGuardRaise = !player && !mPtr.isEmpty()
                    && (mPtr.getClass().isNpc() || mCreatureMelee || hasCreatureSpecialCap(CreatureSpecial_Guard))
                    && (stateData.mStartKey == "brutal guard hold"
                        || stateData.mGroupname == "brutal_weapon_guard_2c"
                        || stateData.mGroupname == "brutal_weapon_guard_2w");
                const bool npcClashGuardRaise = npcAdaptiveGuardRaise
                    && mPtr.getClass().getCreatureStats(mPtr).mBrutalAdrenalineClashGuard;
                const auto poseRules = npcFallbackHistory
                    ? npcFallbackPoseRules(npcLocomotion, blendMask == 0 && stateData.mGroupname.starts_with("weapon"))
                    : npcClashGuardRaise ? npcClashGuardRaiseBlendRules()
                    : npcAdaptiveGuardRaise ? npcGuardRaiseBlendRules()
                    : animsrc->mAnimBlendRules;
                const bool useSmoothAnims = (Settings::game().mSmoothAnimTransitions
                    || animsrc->mImportedNpcBlending || npcFallbackHistory)
                    && !(player && animsrc->mImportedFamilyArms && !playerArm && !familyBounceTorso);
                std::shared_ptr<const SceneUtil::AnimBlendRules> cachedBaseBlendRules;
                bool cachedBaseBlendRulesReady = false;
                std::shared_ptr<const SceneUtil::AnimBlendRules> cachedPrimaryCamRules;
                std::shared_ptr<const SceneUtil::AnimBlendRules> cachedPrimaryArmRules;

                for (AnimSource::ControllerMap::iterator it = animsrc->mControllerMap[blendMask].begin();
                     it != animsrc->mControllerMap[blendMask].end(); ++it)
                {
                    osg::ref_ptr<osg::Node> node = getNodeMap().at(
                        it->first); // this should not throw, we already checked for the node existing in addAnimSource

                    osg::Callback* callback = it->second->getAsCallback();
                    // Keep a newly created item callback alive until the node
                    // takes its reference below, outside the NIF branch.
                    osg::ref_ptr<osg::Callback> independentItemCallback;
                    // The private first-person arm rig uses NIF transforms. Keep
                    // slide joins local to those arms; body/root/camera and the
                    // existing global/imported-NPC blending path are unchanged.
                    if (dynamic_cast<NifOsg::MatrixTransform*>(node.get()))
                    {
                        // The neck already receives the crouch offset from its
                        // RotateController. The scoped camera fade covers the other ancestors.
                        const bool primaryCameraAncestor = primaryCrouchState
                            && (Misc::StringUtils::ciEqual(it->first, "Camera")
                                || Misc::StringUtils::ciEqual(it->first, "Bip01 Pelvis")
                                || Misc::StringUtils::ciEqual(it->first, "Bip01 Spine")
                                || Misc::StringUtils::ciEqual(it->first, "Bip01 Spine1")
                                || Misc::StringUtils::ciEqual(it->first, "Bip01 Spine2"));
                        const bool primaryCrouchNode = primaryCrouchState && (playerArm || primaryCameraAncestor);
                        // A dagger's contest flip is its own authored motion: blending the item
                        // bone would turn it 180 degrees through the arm fade.
                        const bool item = Misc::StringUtils::ciEqual(it->first, "Weapon Bone")
                            || Misc::StringUtils::ciEqual(it->first, "Brutal Left Weapon");
                        const bool clinchItem = clinchArmState && animsrc->mImportedFarArms && item;
                        // Guard entry orders the dagger entity's own .042-second flip before
                        // the arm's .2-second fade. Keep its source clock, including the
                        // independent default-grip reset on lowering the guard.
                        const bool daggerGuardItem = playerArm && animsrc->mImportedDaggerArms && item
                            && (stateData.mGroupname.starts_with("brutal_block")
                                || stateData.mGroupname == "brutal_parrybreak");
                        bool independentDaggerItem = false;
                        if (playerArm && animsrc->mImportedDaggerArms && item)
                        {
                            osg::ref_ptr<DaggerItemState> itemState;
                            osg::UserDataContainer* data = node->getOrCreateUserDataContainer();
                            for (unsigned int i = 0; i < data->getNumUserObjects(); ++i)
                                if (auto* found = dynamic_cast<DaggerItemState*>(data->getUserObject(i)))
                                    itemState = found;
                            if (!itemState)
                                itemState = new DaggerItemState;
                            const AnimState& itemOwner = active->second;
                            const auto initial = animsrc->mDaggerClockStarts.find(itemOwner.mTime);
                            const float itemEntry = initial == animsrc->mDaggerClockStarts.end()
                                ? itemOwner.mStartTime : initial->second;
                            NifOsg::MatrixTransform* armFrame = nullptr;
                            const std::string frameKey = itemOwner.mGroupname + ": dagger arm frame";
                            if (std::any_of(animsrc->getTextKeys().begin(), animsrc->getTextKeys().end(),
                                    [&](const auto& key) { return key.second == frameKey; }))
                            {
                                const bool right = Misc::StringUtils::ciEqual(it->first, "Weapon Bone");
                                const auto frame = getNodeMap().find(
                                    right ? "Brutal Right Dagger Frame" : "Brutal Left Dagger Frame");
                                if (frame != getNodeMap().end())
                                    armFrame = dynamic_cast<NifOsg::MatrixTransform*>(frame->second.get());
                            }
                            const bool isRightWeapon = Misc::StringUtils::ciEqual(it->first, "Weapon Bone");
                            const float throwShiftScale = isRightWeapon ? getBrutalRightDaggerThrowShiftScale() : 1.f;
                            osg::ref_ptr<DaggerItemController> itemController = new DaggerItemController(it->second,
                                itemState, itemOwner.mTime, animsrc->getTextKeys(), itemOwner.mGroupname,
                                itemOwner.mStartTime, itemEntry, itemOwner.mStopTime,
                                itemOwner.mLoopStartTime, itemOwner.mLoopStopTime,
                                isRightWeapon, armFrame, throwShiftScale);
                            if (itemController->valid())
                            {
                                bool stored = false;
                                for (unsigned int i = 0; i < data->getNumUserObjects(); ++i)
                                    stored = stored || data->getUserObject(i) == itemState;
                                if (!stored)
                                    data->addUserObject(itemState);
                                independentItemCallback = itemController;
                                callback = independentItemCallback;
                                independentDaggerItem = true;
                            }
                        }
                        else if (item && node->getUserDataContainer())
                        {
                            // A different family now owns the mount. Its next
                            // dagger draw starts a new independent item state.
                            osg::UserDataContainer* data = node->getUserDataContainer();
                            for (unsigned int i = data->getNumUserObjects(); i-- > 0;)
                                if (dynamic_cast<DaggerItemState*>(data->getUserObject(i)))
                                    data->removeUserObject(i);
                        }
                        if (!clinchItem && !daggerGuardItem && !independentDaggerItem
                            && mRagdollRecoveryControllers.empty()
                            && (useSmoothAnims || slideArmState || clinchArmState || playerHeldState || familyArmState || bodyCrouchState || primaryCrouchNode))
                        {
                            if (!cachedBaseBlendRulesReady)
                            {
                                cachedBaseBlendRules = playerHeldState ? playerHeldBlendRules()
                                    : bodyCrouchState ? bodyCrouchBlendRules(useSmoothAnims ? animsrc->mAnimBlendRules : nullptr)
                                    : clinchArmState ? clinchArmBlendRules(
                                          (useSmoothAnims || familyArmState) ? animsrc->mAnimBlendRules : nullptr,
                                          animsrc->mImportedFarArms)
                                    : slideArmState ? slideArmBlendRules(stateData.mGroupname, stateData.mStartKey)
                                    : useSmoothAnims ? poseRules
                                    : familyArmState ? animsrc->mAnimBlendRules : nullptr;
                                cachedBaseBlendRulesReady = true;
                            }
                            auto rules = cachedBaseBlendRules;
                            if (primaryCrouchNode)
                            {
                                auto& slot = primaryCameraAncestor ? cachedPrimaryCamRules : cachedPrimaryArmRules;
                                if (!slot)
                                    slot = primaryCrouchBlendRules(
                                        rules, primaryCameraAncestor, playerArm && animsrc->mImportedPairedArms);
                                rules = slot;
                            }
                            callback = handleBlendTransform<NifAnimBlendController>(node, it->second,
                                mAnimBlendControllers, stateData, rules, active->second);
                        }
                        else if (playerArm || (!mPtr.isEmpty() && (mPtr.getClass().isNpc() || mCreatureMelee)))
                            // A raw callback now owns this node. Its last displayed
                            // pose must not be replaced by stale cached history
                            // when scoped blending becomes active again.
                            mAnimBlendControllers.erase(node);
                    }
                    else if (useSmoothAnims && mRagdollRecoveryControllers.empty()
                        && dynamic_cast<osgAnimation::Bone*>(node.get()))
                    {
                        callback = handleBlendTransform<BoneAnimBlendController>(node, it->second,
                            mBoneAnimBlendControllers, stateData, poseRules, active->second);
                    }

                    node->addUpdateCallback(callback);
                    mActiveControllers.emplace_back(node, callback);

                    if (blendMask == 0 && node == mAccumRoot)
                    {
                        mAccumCtrl = it->second;

                        // make sure reset is last in the chain of callbacks
                        if (!mResetAccumRootCallback)
                        {
                            mResetAccumRootCallback = new ResetAccumRootCallback;
                            mResetAccumRootCallback->setAccumulate(mAccumulate);
                        }
                        mAccumRoot->addUpdateCallback(mResetAccumRootCallback);
                        mActiveControllers.emplace_back(mAccumRoot, mResetAccumRootCallback);
                    }
                }
            }
        }

        if (!mRagdollPose)
            addControllers();
        if (!mRagdollRecoveryControllers.empty())
        {
            std::unordered_set<const osg::Node*> activeNodes;
            activeNodes.reserve(mActiveControllers.size());
            for (const auto& item : mActiveControllers)
                activeNodes.insert(item.first.get());
            for (const auto& [node, callback] : mRagdollRecoveryControllers)
            {
                const bool driven = activeNodes.contains(node.get());
                dynamic_cast<RagdollRecovery*>(callback.get())->setDriven(driven);
                node->addUpdateCallback(callback);
            }
        }
        if (mSkeleton)
            mSkeleton->bumpCullCacheVersion();
    }

    void Animation::adjustSpeedMult(const std::string& groupname, float speedmult)
    {
        if (!std::isfinite(speedmult) || speedmult < 0.f)
            return;
        AnimStateMap::iterator state(mStates.find(groupname));
        if (state != mStates.end())
            state->second.mSpeedMult = speedmult;
    }

    bool Animation::isPlaying(std::string_view groupname) const
    {
        AnimStateMap::const_iterator state(mStates.find(groupname));
        if (state != mStates.end())
            return state->second.mPlaying;
        return false;
    }

    bool Animation::getInfo(std::string_view groupname, float* complete, float* speedmult, uint32_t* loopcount) const
    {
        AnimStateMap::const_iterator iter = mStates.find(groupname);
        if (iter == mStates.end())
        {
            if (complete)
                *complete = 0.0f;
            if (speedmult)
                *speedmult = 0.0f;
            if (loopcount)
                *loopcount = 0;
            return false;
        }

        if (complete)
        {
            *complete = iter->second.getCompletion();
        }
        if (speedmult)
            *speedmult = iter->second.mSpeedMult;

        if (loopcount)
            *loopcount = iter->second.mLoopCount;
        return true;
    }

    std::string_view Animation::getActiveGroup(BoneGroup boneGroup) const
    {
        if (mDeferredActiveGroupReset)
        {
            if (mRagdollPose)
                return "";
            AnimStateMap::const_iterator active = mStates.end();
            for (AnimStateMap::const_iterator state = mStates.begin(); state != mStates.end(); ++state)
            {
                if (!state->second.blendMaskContains(boneGroup))
                    continue;
                if (state->second.mSource && state->second.mSource->mBodySyncOnly)
                    continue;
                if (active == mStates.end()
                    || active->second.mPriority[boneGroup] < state->second.mPriority[boneGroup])
                    active = state;
            }
            return active == mStates.end() ? "" : std::string_view(active->first);
        }
        if (auto timePtr = mAnimationTimePtr[boneGroup]->getTimePtr())
            for (auto& state : mStates)
                if (state.second.mTime == timePtr)
                    return state.first;
        return "";
    }

    std::string_view Animation::getNpcPairedSource(BoneGroup group) const
    {
        const auto it = mStates.find(getActiveGroup(group));
        if (it == mStates.end() || !it->second.mSource)
            return {};
        return it->second.mSource->mNpcPairedFamily;
    }

    std::optional<osg::Vec3f> Animation::getAttackView() const
    {
        const auto it = mStates.find(getActiveGroup(BoneGroup_RightArm));
        if (it == mStates.end() || !it->second.mSource || !it->second.mSource->mAttackView)
            return std::nullopt;
        const auto sample = it->second.mSource->mAttackView->sampleTransformation(it->second.getTime());
        if (!sample.mRotation)
            return std::nullopt;
        // The camera composes roll, pitch and yaw in that order (OSG row vectors).
        // Lua exposes the opposite sign on each axis.
        const osg::Matrixf m = osg::Matrixf::rotate(*sample.mRotation);
        return osg::Vec3f(-std::asin(std::clamp(m(1, 2), -1.f, 1.f)), std::atan2(m(1, 0), m(1, 1)),
            std::atan2(m(0, 2), m(2, 2)));
    }

    float Animation::getCurrentTime(std::string_view groupname) const
    {
        AnimStateMap::const_iterator iter = mStates.find(groupname);
        if (iter == mStates.end())
            return -1.f;

        return iter->second.getTime();
    }

    void Animation::disable(std::string_view groupname)
    {
        AnimStateMap::iterator iter = mStates.find(groupname);
        if (iter != mStates.end())
        {
            animationEnded(iter->second);
            mStates.erase(iter);
        }
        resetActiveGroups();
    }

    float Animation::getVelocity(std::string_view groupname) const
    {
        if (!mAccumRoot)
            return 0.0f;

        std::map<std::string, float>::const_iterator found = mAnimVelocities.find(groupname);
        if (found != mAnimVelocities.end())
            return found->second;

        // Look in reverse; last-inserted source has priority.
        AnimSourceList::const_reverse_iterator animsrc(mAnimSources.rbegin());
        for (; animsrc != mAnimSources.rend(); ++animsrc)
        {
            if (!sourceInUse(**animsrc))
                continue;
            const SceneUtil::TextKeyMap& keys = (*animsrc)->getTextKeys();
            if (keys.hasGroupStart(groupname))
                break;
        }
        if (animsrc == mAnimSources.rend())
            return 0.0f;

        float velocity = 0.0f;
        const SceneUtil::TextKeyMap& keys = (*animsrc)->getTextKeys();

        const AnimSource::ControllerMap& ctrls = (*animsrc)->mControllerMap[0];
        for (AnimSource::ControllerMap::const_iterator it = ctrls.begin(); it != ctrls.end(); ++it)
        {
            if (Misc::StringUtils::ciEqual(it->first, mAccumRoot->getName()))
            {
                velocity = calcAnimVelocity(keys, it->second, mAccumulate, groupname);
                break;
            }
        }

        // If there's no velocity, keep looking
        if (!(velocity > 1.0f))
        {
            AnimSourceList::const_reverse_iterator animiter = mAnimSources.rbegin();
            while (*animiter != *animsrc)
                ++animiter;

            while (!(velocity > 1.0f) && ++animiter != mAnimSources.rend())
            {
                if (!sourceInUse(**animiter))
                    continue;
                const SceneUtil::TextKeyMap& keys2 = (*animiter)->getTextKeys();

                const AnimSource::ControllerMap& ctrls2 = (*animiter)->mControllerMap[0];
                for (AnimSource::ControllerMap::const_iterator it = ctrls2.begin(); it != ctrls2.end(); ++it)
                {
                    if (Misc::StringUtils::ciEqual(it->first, mAccumRoot->getName()))
                    {
                        velocity = calcAnimVelocity(keys2, it->second, mAccumulate, groupname);
                        break;
                    }
                }
            }
        }

        mAnimVelocities.emplace(groupname, velocity);

        return velocity;
    }

    void Animation::updatePosition(float oldtime, float newtime, osg::Vec3f& position)
    {
        // Get the difference from the last update, and move the position
        osg::Vec3f off = osg::componentMultiply(mAccumCtrl->getTranslation(newtime), mAccumulate);
        position += off - osg::componentMultiply(mAccumCtrl->getTranslation(oldtime), mAccumulate);
    }

    std::optional<ProjectileContact> Animation::findProjectileContact(
        const osg::Vec3f& hitPosition, const osg::Vec3f& direction, osg::Node* within) const
    {
        // Attachment of missiles to the body follows sunspotdark/morrowind-modern-physics
        // (https://github.com/sunspotdark/morrowind-modern-physics, commit eb50a40), GPLv3.
        osg::Node* searched = within != nullptr ? within : mInsert.get();
        if (searched == nullptr || direction.length2() < 1e-6f)
            return std::nullopt;
        osg::Vec3f flight = direction;
        flight.normalize();

        // The physical hit is on the actor's collision capsule, which is larger than the body. The missile
        // goes in where its line meets what is seen (armour and clothes, not other stuck missiles).
        // A shield can be held well out in front of the body that was hit.
        const float before = within != nullptr ? 140.f : 40.f;
        constexpr float searchDepth = 90.f;
        // The intersection runs in the frame of what holds the searched node.
        osg::Matrixf aboveToWorld;
        {
            const osg::NodePathList paths = searched->getParentalNodePaths();
            if (paths.empty())
                return std::nullopt;
            osg::NodePath path = paths.front();
            path.pop_back();
            aboveToWorld = osg::computeLocalToWorld(path);
        }
        const osg::Matrixf worldToAbove = osg::Matrixf::inverse(aboveToWorld);
        const auto trace = [&](const osg::Vec3f& point) -> std::optional<ProjectileContact> {
            osg::ref_ptr<osgUtil::LineSegmentIntersector> intersector
                = new osgUtil::LineSegmentIntersector(osgUtil::Intersector::MODEL,
                    (point - flight * before) * worldToAbove, (point + flight * searchDepth) * worldToAbove);
            osgUtil::IntersectionVisitor visitor(intersector);
            visitor.setTraversalMask(~static_cast<unsigned int>(Mask_Effect));
            searched->accept(visitor);
            for (const auto& intersection : intersector->getIntersections())
            {
                const int part = within != nullptr ? ESM::PRT_Shield : getPartForNodePath(intersection.nodePath);
                if (within == nullptr && (part == ESM::PRT_Weapon || part == ESM::PRT_Shield || part == ESM::PRT_Hair))
                    continue;
                osg::Vec3f normal = osg::Matrixf::transform3x3(worldToAbove, intersection.getWorldIntersectNormal());
                if (normal.normalize() < 1e-4f)
                    normal = -flight;
                else if (normal * flight > 0.f)
                    normal = -normal;
                return ProjectileContact{ intersection.getWorldIntersectPoint() * aboveToWorld, normal, part };
            }
            return std::nullopt;
        };
        auto surface = trace(hitPosition);
        if (!surface && within == nullptr)
        {
            // Physical projectiles sweep a 1u sphere; probe a tight 1.5u ring around the
            // center ray so arrows grazing a shoulder/limb silhouette still connect cleanly.
            osg::Vec3f u = flight ^ osg::Z_AXIS;
            if (u.normalize() < 1e-4f)
                u = flight ^ osg::X_AXIS;
            u.normalize();
            const osg::Vec3f v = flight ^ u;
            constexpr float edgeRadius = 1.5f;
            for (const osg::Vec3f& offset : { u * edgeRadius, -u * edgeRadius, v * edgeRadius, -v * edgeRadius })
            {
                surface = trace(hitPosition + offset);
                if (surface)
                    break;
            }
        }
        if (!surface && within != nullptr && mPtr == MWBase::Environment::get().getWorld()->getPlayerPtr())
        {
            // The raised player shield has a gameplay volume in front of the body. Its first-person mesh
            // uses the viewmodel pose and projection. Find a nearby point on the board after a confirmed block.
            osg::ComputeBoundsVisitor bounds;
            bounds.setTraversalMask(~static_cast<unsigned int>(Mask_Effect));
            within->accept(bounds);
            if (bounds.getBoundingBox().valid())
            {
                const osg::Vec3f center = bounds.getBoundingBox().center() * aboveToWorld;
                const osg::Vec3f offset = hitPosition - center;
                const osg::Vec3f across = offset - flight * (offset * flight);
                for (float scale : { .65f, .3f, 0.f })
                {
                    surface = trace(center + across * scale);
                    if (surface)
                        break;
                }
            }
        }
        return surface;
    }

    ProjectileAttachment Animation::attachStuckProjectile(VFS::Path::NormalizedView model, const ProjectileContact& contact,
        const osg::Vec3f& direction, const ESM::RefId& item, osg::Node* within, float embedOverride,
        std::uint64_t attackId)
    {
        osg::Vec3f flight = direction;
        if (flight.normalize() < 1e-4f)
            return ProjectileAttachment::NoSurface;
        // Deeper in flesh than in a shield board; sharp thrown melee weapons can pierce deeper.
        const float embed = embedOverride >= 0.f ? embedOverride : (within != nullptr ? 3.f : 6.f);
        const osg::Vec3f tipPosition = contact.mPosition + flight * embed;
        const osg::Vec3f boneProbe = contact.mPosition + flight * std::min(embed, 6.f);

        osg::Group* parent = nullptr;
        osg::Matrixf parentToWorld;
        std::string_view bone;
        if (within != nullptr)
        {
            parent = within->asGroup();
            const osg::NodePathList paths = within->getParentalNodePaths();
            if (parent == nullptr || paths.empty())
                return ProjectileAttachment::NoSurface;
            parentToWorld = osg::computeLocalToWorld(paths.front());
        }
        else
        {
            // The bone nearest the tip, among those that move the body: not the root, which carries the walk,
            // and not the attachment bones of weapons and shields.
            std::set<const osg::Node*> aboveBody;
            for (const osg::Node* up = mAccumRoot.get(); up != nullptr && up != mInsert.get();
                 up = up->getNumParents() > 0 ? up->getParent(0) : nullptr)
                aboveBody.insert(up);
            float closest = std::numeric_limits<float>::max();
            for (const auto& [name, node] : getNodeMap())
            {
                if (aboveBody.count(node.get()) != 0)
                    continue;
                const std::string lower = Misc::StringUtils::lowerCase(name);
                if (lower.find("weapon") != std::string::npos || lower.find("shield") != std::string::npos
                    || lower.find("arrow") != std::string::npos || lower.find("quiver") != std::string::npos
                    || lower.find("camera") != std::string::npos)
                    continue;
                const osg::NodePathList paths = node->getParentalNodePaths();
                if (paths.empty())
                    continue;
                const osg::Matrixf toWorld = osg::computeLocalToWorld(paths.front());
                const float distance = (toWorld.getTrans() - boneProbe).length2();
                if (distance < closest)
                {
                    closest = distance;
                    parent = node.get();
                    parentToWorld = toWorld;
                    bone = name;
                }
            }
            if (parent == nullptr)
                return ProjectileAttachment::NoSurface;
        }

        const auto result = addStuckProjectile(model, tipPosition, flight, item, *parent, parentToWorld, bone);
        if (result == ProjectileAttachment::Attached)
            mStuckProjectiles.back().mAttackId = attackId;
        return result;
    }

    bool Animation::hasStuckProjectile(const ESM::RefId& item, std::uint64_t attackId) const
    {
        if (attackId == 0 || item.empty())
            return false;
        const auto it = std::find_if(mStuckProjectiles.begin(), mStuckProjectiles.end(), [&](const auto& stuck) {
            return stuck.mAttackId == attackId && stuck.mItem == item && !stuck.mBone.empty();
        });
        if (it == mStuckProjectiles.end())
            return false;
        osg::ref_ptr<osg::Group> group;
        return it->mParent.lock(group) && group->containsNode(it->mNode);
    }

    bool Animation::detachStuckProjectile(const ESM::RefId& item, std::uint64_t attackId)
    {
        if (attackId == 0 || item.empty())
            return false;
        const auto it = std::find_if(mStuckProjectiles.begin(), mStuckProjectiles.end(), [&](const auto& stuck) {
            return stuck.mAttackId == attackId && stuck.mItem == item && !stuck.mBone.empty();
        });
        if (it == mStuckProjectiles.end())
            return false;
        osg::ref_ptr<osg::Group> group;
        const bool live = it->mParent.lock(group) && group->containsNode(it->mNode);
        if (live)
            group->removeChild(it->mNode);
        mStuckProjectiles.erase(it);
        saveBodyProjectiles();
        return live;
    }

    static float projectileModelTip(osg::Node& projectile, bool backward)
    {
        osg::ComputeBoundsVisitor bounds;
        projectile.accept(bounds);
        const auto& box = bounds.getBoundingBox();
        return box.valid() ? (backward ? box.yMin() : box.yMax()) : 0.f;
    }

    ProjectileAttachment Animation::addStuckProjectile(
        VFS::Path::NormalizedView model, const osg::Vec3f& tipPosition,
        const osg::Vec3f& flight, const ESM::RefId& item, osg::Group& parent, const osg::Matrixf& parentToWorld,
        std::string_view bone)
    {
        constexpr float nearbyRadius = 10.f;
        constexpr std::size_t maxNearby = 3;
        std::size_t sameSurface = 0;
        std::size_t nearby = 0;
        for (const auto& stuck : mStuckProjectiles)
        {
            if (bone.empty() ? stuck.mParent.get() != &parent : stuck.mBone.empty())
                continue;
            osg::ref_ptr<osg::Group> anchor;
            if (!stuck.mParent.lock(anchor) || !anchor->containsNode(stuck.mNode))
                continue;
            if (++sameSurface >= ESM::AnimationState::MaxStuckProjectiles)
                return ProjectileAttachment::Crowded;

            osg::Matrixf anchorToWorld = parentToWorld;
            if (anchor != &parent)
            {
                const auto paths = anchor->getParentalNodePaths();
                if (paths.empty())
                    continue;
                anchorToWorld = osg::computeLocalToWorld(paths.front());
            }
            const auto offset = stuck.mTipInParent * anchorToWorld - tipPosition;
            if (offset.length2() < nearbyRadius * nearbyRadius && ++nearby >= maxNearby)
                return ProjectileAttachment::Crowded;
        }

        osg::ref_ptr<osg::Node> projectile = mResourceSystem->getSceneManager()->getInstance(model);
        const bool backward = projectileModelFacesBackward(model);
        const float tip = projectileModelTip(*projectile, backward);
        osg::Vec3f modelForward = backward ? -flight : flight;
        if (modelForward.normalize() < 1e-4f)
            modelForward = osg::Y_AXIS;

        osg::Vec3f right = modelForward ^ osg::Z_AXIS;
        if (right.normalize() < 1e-4f)
            right = osg::X_AXIS;
        osg::Vec3f up = right ^ modelForward;
        if (up.normalize() < 1e-4f)
            up = osg::Z_AXIS;
        right = modelForward ^ up;
        right.normalize();
        const osg::Matrixf rotation(right.x(), right.y(), right.z(), 0.f, modelForward.x(), modelForward.y(),
            modelForward.z(), 0.f, up.x(), up.y(), up.z(), 0.f, 0.f, 0.f, 0.f, 1.f);
        const osg::Matrixf projectileToWorld = rotation * osg::Matrixf::translate(tipPosition - modelForward * tip);

        osg::Matrixf invParent;
        if (!invParent.invert(parentToWorld))
            return ProjectileAttachment::NoSurface;
        const osg::Matrixf local = projectileToWorld * invParent;
        for (std::size_t i = 0; i < 16; ++i)
            if (!std::isfinite(local.ptr()[i]))
                return ProjectileAttachment::NoSurface;
        mountProjectile(*projectile, parent, local, item, bone, tip);
        if (!bone.empty())
            saveBodyProjectiles();
        return ProjectileAttachment::Attached;
    }

    void Animation::saveBodyProjectiles() const
    {
        auto& saved = mPtr.getRefData().getAnimationState().mBodyProjectiles;
        saved.clear();
        for (const auto& stuck : mStuckProjectiles)
        {
            if (saved.size() >= ESM::AnimationState::MaxStuckProjectiles)
                break;
            if (stuck.mBone.empty() || stuck.mItem.empty() || !stuck.mNode)
                continue;
            osg::ref_ptr<osg::Group> anchor;
            if (!stuck.mParent.lock(anchor) || !anchor->containsNode(stuck.mNode))
                continue;
            const osg::Matrixf matrix(stuck.mNode->getMatrix());
            bool finite = true;
            for (std::size_t i = 0; i < 16; ++i)
            {
                if (!std::isfinite(matrix.ptr()[i]))
                {
                    finite = false;
                    break;
                }
            }
            if (!finite)
                continue;
            auto& entry = saved.emplace_back();
            entry.mBone = stuck.mBone;
            entry.mItem = stuck.mItem;
            std::copy_n(matrix.ptr(), entry.mTransform.size(), entry.mTransform.begin());
        }
    }

    void Animation::restoreBodyProjectiles()
    {
        if (mPtr.isEmpty() || !mPtr.getClass().isActor())
            return;
        const auto& saved = mPtr.getRefData().getAnimationState().mBodyProjectiles;
        if (saved.empty())
            return;
        const auto& nodes = getNodeMap();
        for (const auto& entry : saved)
            if (const auto bone = nodes.find(entry.mBone); bone != nodes.end())
                restoreStuckProjectile(*bone->second, entry.mItem, osg::Matrixf(entry.mTransform.data()), entry.mBone);
    }

    void Animation::restoreStuckProjectile(osg::Group& parent, const ESM::RefId& item, const osg::Matrixf& transform,
        std::string_view bone)
    {
        const auto* record = MWBase::Environment::get().getESMStore()->get<ESM::Weapon>().search(item);
        if (!record || record->mModel.empty())
            return;
        try
        {
            const auto model = Misc::ResourceHelpers::correctMeshPath(record->mModel.getNormalized());
            const auto projectile = mResourceSystem->getSceneManager()->getInstance(model);
            mountProjectile(*projectile, parent, transform, item, bone,
                projectileModelTip(*projectile, projectileModelFacesBackward(model)));
        }
        catch (const std::exception& error)
        {
            Log(Debug::Warning) << "Could not restore embedded projectile " << item << ": " << error.what();
        }
    }

    void Animation::mountProjectile(osg::Node& projectile, osg::Group& parent, const osg::Matrixf& transform,
        const ESM::RefId& item, std::string_view bone, float modelTip)
    {
        osg::ref_ptr<osg::MatrixTransform> attached = new osg::MatrixTransform(transform);
        // A missile is visible without becoming a hit surface for another missile.
        attached->setNodeMask(Mask_Effect);
        attached->setName("Brutal Stuck Projectile");
        attached->addChild(&projectile);
        if (mSkeleton)
            mSkeleton->bumpStructureVersion();
        parent.addChild(attached);
        mStuckProjectiles.push_back(
            { &parent, std::move(attached), item, std::string(bone), osg::Vec3f(0.f, modelTip, 0.f) * transform });
    }

    float Animation::mapToOriginalGroupTime(std::string_view group, float time, bool relative) const
    {
        const auto state = mStates.find(group);
        if (state == mStates.end() || !state->second.mSource || !state->second.mSource->mRemapWeaponTime)
            return time;
        const AnimSource* playing = state->second.mSource.get();
        const auto key = std::make_pair(std::string(group), playing);
        auto found = mGroupTimeMaps.find(key);
        if (found == mGroupTimeMaps.end())
        {
            GroupTimeMap map;
            const AnimSource* original = nullptr;
            for (const auto& source : mAnimSources)
                if (source->getTextKeys().hasGroupStart(group))
                {
                    original = source.get();
                    break;
                }
            if (original != nullptr && original != playing)
            {
                const std::string prefix = std::string(group) + ": ";
                std::map<std::string, float> originalTimes;
                map.mOriginalStart = std::numeric_limits<float>::max();
                for (const auto& [at, label] : original->getTextKeys())
                    if (label.starts_with(prefix))
                    {
                        originalTimes.emplace(label, at);
                        map.mOriginalStart = std::min(map.mOriginalStart, at);
                    }
                map.mPlayingStart = std::numeric_limits<float>::max();
                const std::string fastPrefix = prefix + "shoot fast ";
                for (const auto& [at, label] : playing->getTextKeys())
                    if (label.starts_with(prefix))
                    {
                        map.mPlayingStart = std::min(map.mPlayingStart, at);
                        const bool fastBow = label.starts_with(fastPrefix);
                        const std::string equivalent = fastBow ? prefix + "shoot " + label.substr(fastPrefix.size())
                                                               : label;
                        if (const auto match = originalTimes.find(equivalent); match != originalTimes.end())
                            (fastBow ? map.mFastBowTable : map.mTable).emplace_back(at, match->second);
                    }
                std::sort(map.mTable.begin(), map.mTable.end());
                std::sort(map.mFastBowTable.begin(), map.mFastBowTable.end());
            }
            found = mGroupTimeMaps.emplace(key, std::move(map)).first;
        }
        const GroupTimeMap& map = found->second;
        const float at = relative ? time + map.mPlayingStart : time;
        const auto& table = !map.mFastBowTable.empty() && at >= map.mFastBowTable.front().first
            ? map.mFastBowTable : map.mTable;
        if (table.empty())
            return time;
        float mapped = table.back().second;
        if (at <= table.front().first)
            mapped = table.front().second;
        else
            for (std::size_t i = 1; i < table.size(); ++i)
                if (at <= table[i].first)
                {
                    const auto& [a0, b0] = table[i - 1];
                    const auto& [a1, b1] = table[i];
                    const float u = a1 > a0 ? (at - a0) / (a1 - a0) : 1.f;
                    mapped = b0 + (b1 - b0) * u;
                    break;
                }
        return relative ? mapped - map.mOriginalStart : mapped;
    }

    std::optional<osg::Vec3f> Animation::intersectNode(
        osg::Node* node, const osg::Vec3f& from, const osg::Vec3f& to) const
    {
        if (node == nullptr)
            return std::nullopt;
        const osg::NodePathList paths = node->getParentalNodePaths();
        if (paths.empty())
            return std::nullopt;
        osg::NodePath path = paths.front();
        path.pop_back();
        const osg::Matrixf aboveToWorld = osg::computeLocalToWorld(path);
        const osg::Matrixf worldToAbove = osg::Matrixf::inverse(aboveToWorld);
        osg::ref_ptr<osgUtil::LineSegmentIntersector> intersector = new osgUtil::LineSegmentIntersector(
            osgUtil::Intersector::MODEL, from * worldToAbove, to * worldToAbove);
        intersector->setIntersectionLimit(osgUtil::LineSegmentIntersector::LIMIT_NEAREST);
        osgUtil::IntersectionVisitor visitor(intersector);
        // Missiles already stuck in it are not part of it.
        visitor.setTraversalMask(~static_cast<unsigned int>(Mask_Effect));
        node->accept(visitor);
        if (!intersector->containsIntersections())
            return std::nullopt;
        return intersector->getFirstIntersection().getWorldIntersectPoint() * aboveToWorld;
    }

    void Animation::removeStuckProjectiles()
    {
        for (const StuckProjectile& stuck : mStuckProjectiles)
            if (osg::ref_ptr<osg::Group> group; stuck.mParent.lock(group))
                group->removeChild(stuck.mNode);
        mStuckProjectiles.clear();
    }

    void Animation::syncStuckProjectiles()
    {
        // Gone with the part it was stuck in (an unequipped shield), or taken from the body.
        std::map<ESM::RefId, int> shown;
        bool bodyChanged = false;
        for (auto it = mStuckProjectiles.rbegin(); it != mStuckProjectiles.rend();)
        {
            osg::ref_ptr<osg::Group> group;
            bool keep = it->mParent.lock(group) && group->containsNode(it->mNode);
            if (keep && !it->mBone.empty() && !it->mItem.empty())
            {
                const int carried = mPtr.getClass().getContainerStore(mPtr).count(it->mItem);
                keep = ++shown[it->mItem] <= carried;
            }
            if (keep)
            {
                ++it;
                continue;
            }
            if (group)
                group->removeChild(it->mNode);
            bodyChanged |= !it->mBone.empty();
            it = std::make_reverse_iterator(mStuckProjectiles.erase(std::next(it).base()));
        }
        if (bodyChanged)
            saveBodyProjectiles();
    }

    osg::Vec3f Animation::advanceAnimationStates(float duration)
    {
        osg::Vec3f movement(0.f, 0.f, 0.f);
        if (!std::isfinite(duration) || duration < 0.f)
            return movement;
        bool anyEnded = false;
        AnimStateMap::iterator stateiter = mStates.begin();
        while (stateiter != mStates.end())
        {
            AnimState& state = stateiter->second;
            if (mPlayScriptedOnly && !state.mPriority.contains(MWMechanics::Priority_Scripted))
            {
                ++stateiter;
                continue;
            }

            const SceneUtil::TextKeyMap& textkeys = state.mSource->getTextKeys();
            auto textkey = textkeys.upperBound(state.getTime());

            float timepassed = duration * state.mSpeedMult;
            if (!std::isfinite(timepassed) || timepassed < 0.f || !std::isfinite(state.getTime()))
            {
                ++stateiter;
                continue;
            }

            constexpr std::uint32_t maxLoopsPerTick = 16;
            std::uint32_t loopIterations = 0;
            while (state.mPlaying)
            {
                if (!state.shouldLoop())
                {
                    float targetTime = state.getTime() + timepassed;
                    if (!std::isfinite(targetTime))
                        break;
                    if (textkey == textkeys.end() || textkey->first > targetTime)
                    {
                        if (mAccumCtrl && state.mTime == mAnimationTimePtr[0]->getTimePtr())
                            updatePosition(state.getTime(), targetTime, movement);
                        state.setTime(std::min(targetTime, state.mStopTime));
                    }
                    else
                    {
                        if (mAccumCtrl && state.mTime == mAnimationTimePtr[0]->getTimePtr())
                            updatePosition(state.getTime(), textkey->first, movement);
                        state.setTime(textkey->first);
                    }

                    state.mPlaying = (state.getTime() < state.mStopTime);
                    timepassed = targetTime - state.getTime();

                    if (!handleTextKeys(state, textkey))
                        return movement;
                }
                if (state.shouldLoop())
                {
                    if (loopIterations > maxLoopsPerTick + 2)
                        break;

                    const float loopLength = state.mLoopStopTime - state.mLoopStartTime;
                    if (loopIterations >= maxLoopsPerTick && loopLength > 0.f && std::isfinite(loopLength)
                        && timepassed >= loopLength)
                    {
                        const double fullLoops = std::floor(static_cast<double>(timepassed) / loopLength);
                        const std::uint32_t skippable = state.mLoopCount > 1 ? state.mLoopCount - 1 : 0;
                        const std::uint32_t skip = fullLoops >= static_cast<double>(skippable)
                            ? skippable
                            : static_cast<std::uint32_t>(fullLoops);
                        if (skip > 0)
                        {
                            state.mLoopCount -= skip;
                            timepassed = static_cast<float>(std::max(
                                0.0, static_cast<double>(timepassed) - static_cast<double>(skip) * loopLength));
                        }
                        if (timepassed >= loopLength && state.mLoopCount > 1)
                            timepassed = std::fmod(timepassed, loopLength);
                    }

                    ++loopIterations;
                    state.mLoopCount--;
                    state.setTime(state.mLoopStartTime);
                    state.mEntryTime = state.mLoopStartTime;
                    state.mPlaying = true;

                    textkey = textkeys.lowerBound(state.getTime());
                    if (!handleTextKeys(state, textkey))
                        return movement;

                    if (state.getTime() >= state.mLoopStopTime)
                        break;
                }

                if (!std::isfinite(timepassed) || timepassed <= 0.0f)
                    break;
            }

            if (!state.mPlaying && state.mAutoDisable)
            {
                animationEnded(stateiter->second);
                stateiter = mStates.erase(stateiter);
                anyEnded = true;
            }
            else
                ++stateiter;
        }
        if (anyEnded)
            resetActiveGroups();
        return movement;
    }

    osg::Vec3f Animation::runAnimation(float duration)
    {
        flushDeferredActiveGroupReset();
        if (!mStuckProjectiles.empty())
        {
            mStuckProjectileCheck += duration;
            if (mStuckProjectileCheck >= 0.25f)
            {
                mStuckProjectileCheck = 0.f;
                syncStuckProjectiles();
            }
        }
        if (mRagdollRecoveryProgress)
        {
            *mRagdollRecoveryProgress=std::min(1.f,*mRagdollRecoveryProgress+duration/mRagdollRecoveryDuration);
            if (*mRagdollRecoveryProgress>=1.f)
            {
                for (const auto& [node,callback]:mRagdollRecoveryControllers)
                {
                    dynamic_cast<RagdollRecovery*>(callback.get())->finish(static_cast<osg::MatrixTransform*>(node.get()));
                    node->removeUpdateCallback(callback);
                }
                mRagdollRecoveryControllers.clear();mRagdollRecoveryProgress.reset();
                mRagdollRecoveryExtensionBudget = 0.f;
                // Seed normal pose history with the completed get-up before
                // its next transition asks for a blend from that state.
                resetActiveGroups();
                setActive(mRequestedActive);
            }
        }
        osg::Vec3f movement = advanceAnimationStates(duration);
        updateEffects();

        updateRotationControllers();
        if (mRootController && (std::abs(mLegsYawRadians) > .001f || std::abs(mBodyPitchRadians) > .001f))
            movement = osg::Quat(mLegsYawRadians, osg::Vec3f(0, 0, 1)) * movement;

        return movement;
    }

    void Animation::setLoopingEnabled(std::string_view groupname, bool enabled)
    {
        AnimStateMap::iterator state(mStates.find(groupname));
        if (state != mStates.end())
            state->second.mLoopingEnabled = enabled;
    }

    void loadBonesFromFile(
        osg::ref_ptr<osg::Node>& baseNode, VFS::Path::NormalizedView model, Resource::ResourceSystem* resourceSystem)
    {
        osg::ref_ptr<const osg::Node> node = resourceSystem->getSceneManager()->getTemplate(model);
        if (!node)
            return;
        osg::ref_ptr<osg::Node> sheathSkeleton(
            const_cast<osg::Node*>(node.get())); // const-trickery required because there is no const version of NodeVisitor

        GetExtendedBonesVisitor getBonesVisitor;
        sheathSkeleton->accept(getBonesVisitor);
        for (auto& nodePair : getBonesVisitor.mFoundBones)
        {
            SceneUtil::FindByNameVisitor findVisitor(nodePair.second->getName());
            baseNode->accept(findVisitor);

            osg::Group* sheathParent = findVisitor.mFoundNode;
            if (sheathParent)
            {
                osg::Node* copy = static_cast<osg::Node*>(nodePair.first->clone(osg::CopyOp::DEEP_COPY_NODES));
                sheathParent->addChild(copy);
            }
        }
    }

    void injectCustomBones(
        osg::ref_ptr<osg::Node>& node, const std::string& model, Resource::ResourceSystem* resourceSystem)
    {
        if (model.empty())
            return;

        std::string animationPath = model;
        if (animationPath.find("meshes") == 0)
        {
            animationPath.replace(0, 6, "animations");
        }
        animationPath.replace(animationPath.size() - 4, 4, "/");

        for (const VFS::Path::Normalized& name : resourceSystem->getVFS()->getRecursiveDirectoryIterator(animationPath))
        {
            if (Misc::getFileExtension(name) == "nif")
                loadBonesFromFile(node, name, resourceSystem);
        }
    }

    osg::ref_ptr<osg::Node> getModelInstance(Resource::ResourceSystem* resourceSystem, const std::string& model,
        bool baseonly, bool inject, const std::string& defaultSkeleton)
    {
        Resource::SceneManager* sceneMgr = resourceSystem->getSceneManager();
        if (baseonly)
        {
            typedef std::map<std::string, osg::ref_ptr<osg::Node>> Cache;
            static Cache cache;
            Cache::iterator found = cache.find(model);
            if (found == cache.end())
            {
                osg::ref_ptr<osg::Node> created = sceneMgr->getInstance(VFS::Path::toNormalized(model));

                if (inject)
                {
                    injectCustomBones(created, defaultSkeleton, resourceSystem);
                    injectCustomBones(created, model, resourceSystem);
                }

                SceneUtil::CleanObjectRootVisitor removeDrawableVisitor;
                created->accept(removeDrawableVisitor);
                removeDrawableVisitor.remove();

                cache.insert(std::make_pair(model, created));

                return sceneMgr->getInstance(created);
            }
            else
                return sceneMgr->getInstance(found->second);
        }
        else
        {
            osg::ref_ptr<osg::Node> created = sceneMgr->getInstance(VFS::Path::toNormalized(model));

            if (inject)
            {
                injectCustomBones(created, defaultSkeleton, resourceSystem);
                injectCustomBones(created, model, resourceSystem);
            }

            return created;
        }
    }

    void Animation::setObjectRoot(const std::string& model, bool forceskeleton, bool baseonly, bool isCreature)
    {
        // A rebuilt skeleton must not retain snapshots of detached nodes.
        // World resumes ownership if the actor still has an active ragdoll.
        endRagdollPose();
        for (const auto& [node, callback] : mRagdollRecoveryControllers)
            node->removeUpdateCallback(callback);
        mRagdollRecoveryControllers.clear();
        mRagdollRecoveryProgress.reset();
        removeStuckProjectiles();
        osg::ref_ptr<osg::StateSet> previousStateset;
        if (mObjectRoot)
        {
            if (mLightListCallback)
                mObjectRoot->removeCullCallback(mLightListCallback);
            if (mTransparencyUpdater)
                mObjectRoot->removeCullCallback(mTransparencyUpdater);
            if (mGlowUpdater)
                mObjectRoot->removeUpdateCallback(mGlowUpdater);
            previousStateset = mObjectRoot->getStateSet();
            while (mObjectRoot->getNumParents() > 0)
                mObjectRoot->getParent(0)->removeChild(mObjectRoot);
        }
        mGlowUpdater = nullptr;
        mObjectRoot = nullptr;
        mSkeleton = nullptr;

        {
            std::lock_guard<std::mutex> lock(mNodeMapMutex);
            mNodeMap.clear();
            mNodeMapCreated.store(false, std::memory_order_release);
        }
        mRagdollBoneNodeCache.clear();
        mActiveControllers.clear();
        // These maps own node references. A family/equipment rebuild replaces
        // every node, so cached blends must not keep the detached rig alive.
        mAnimBlendControllers.clear();
        mBoneAnimBlendControllers.clear();
        mNpcRootBindRotation.reset();
        mUnkeyedNpcRoot = nullptr;
        mAccumRoot = nullptr;
        mAccumCtrl = nullptr;
        // Still holds the callbacks nested after it on the old accumulation root, which it would bring to the new one
        mResetAccumRootCallback = nullptr;
        mHeadController = nullptr;
        mSpineController = nullptr;
        mRootController = nullptr;

        std::string defaultSkeleton;
        bool inject = false;

        if (Settings::game().mUseAdditionalAnimSources && !mPtr.isEmpty() && mPtr.getClass().isActor())
        {
            if (isCreature)
            {
                MWWorld::LiveCellRef<ESM::Creature>* ref = mPtr.get<ESM::Creature>();
                if (ref->mBase->mFlags & ESM::Creature::Bipedal)
                {
                    defaultSkeleton = Settings::models().mXbaseanim.get().value();
                    inject = true;
                }
            }
            else
            {
                inject = true;
                MWWorld::LiveCellRef<ESM::NPC>* ref = mPtr.get<ESM::NPC>();
                if (!ref->mBase->mModel.empty())
                {
                    // If NPC has a custom animation model attached, we should inject bones from default skeleton for
                    // given race and gender as well Since it is a quite rare case, there should not be a noticable
                    // performance loss Note: consider that player and werewolves have no custom animation files
                    // attached for now
                    const MWWorld::ESMStore& store = *MWBase::Environment::get().getESMStore();
                    const ESM::Race* race = store.get<ESM::Race>().find(ref->mBase->mRace);

                    const bool firstPerson = false;
                    const bool isBeast = (race->mData.mFlags & ESM::Race::Beast) != 0;
                    const bool isFemale = !ref->mBase->isMale();
                    const bool werewolf = false;

                    defaultSkeleton = Misc::ResourceHelpers::correctActorModelPath(
                        VFS::Path::toNormalized(getActorSkeleton(firstPerson, isFemale, isBeast, werewolf)),
                        mResourceSystem->getVFS());
                }
            }
        }

        if (!forceskeleton)
        {
            osg::ref_ptr<osg::Node> created
                = getModelInstance(mResourceSystem, model, baseonly, inject, defaultSkeleton);
            mInsert->addChild(created);
            mObjectRoot = created->asGroup();
            if (!mObjectRoot)
            {
                mInsert->removeChild(created);
                mObjectRoot = new osg::Group;
                mObjectRoot->addChild(created);
                mInsert->addChild(mObjectRoot);
            }
            osg::ref_ptr<SceneUtil::Skeleton> skel = dynamic_cast<SceneUtil::Skeleton*>(mObjectRoot.get());
            if (skel)
                mSkeleton = skel.get();
        }
        else
        {
            osg::ref_ptr<osg::Node> created
                = getModelInstance(mResourceSystem, model, baseonly, inject, defaultSkeleton);
            osg::ref_ptr<SceneUtil::Skeleton> skel = dynamic_cast<SceneUtil::Skeleton*>(created.get());
            if (!skel)
            {
                skel = new SceneUtil::Skeleton;
                skel->addChild(created);
            }
            mSkeleton = skel.get();
            mObjectRoot = skel;
            mInsert->addChild(mObjectRoot);
        }

        // osgAnimation formats with skeletons should have their nodemap be bone instances
        // FIXME: better way to detect osgAnimation here instead of relying on extension?
        mRequiresBoneMap = mSkeleton != nullptr && !Misc::StringUtils::ciEndsWith(model, ".nif");
        if (const auto root = getNodeMap().find("bip01"); root != getNodeMap().end())
            if (const auto* nif = dynamic_cast<const NifOsg::MatrixTransform*>(root->second.get()))
                mNpcRootBindRotation = nif->mRotationScale;

        if (previousStateset)
            mObjectRoot->setStateSet(previousStateset);

        if (isCreature)
        {
            SceneUtil::RemoveTriBipVisitor removeTriBipVisitor;
            mObjectRoot->accept(removeTriBipVisitor);
            removeTriBipVisitor.remove();
        }

        if (!mLightListCallback)
            mLightListCallback = new SceneUtil::LightListCallback;
        mObjectRoot->addCullCallback(mLightListCallback);
        if (mTransparencyUpdater)
            mObjectRoot->addCullCallback(mTransparencyUpdater);
        restoreBodyProjectiles();
    }

    osg::Group* Animation::getObjectRoot()
    {
        return mObjectRoot.get();
    }

    osg::Group* Animation::getOrCreateObjectRoot()
    {
        if (mObjectRoot)
            return mObjectRoot.get();

        mObjectRoot = new osg::Group;
        mInsert->addChild(mObjectRoot);
        return mObjectRoot.get();
    }

    void Animation::addSpellCastGlow(const osg::Vec4f& color, float glowDuration)
    {
        if (!mGlowUpdater || (mGlowUpdater->isDone() || (mGlowUpdater->isPermanentGlowUpdater() == true)))
        {
            if (mCorpseBatcher && hasCorpseRegistration())
                mCorpseBatcher->unbake(mPtr.mRef);
            if (mObjectRoot && mGlowUpdater && mGlowUpdater->isDone())
                mObjectRoot->removeUpdateCallback(mGlowUpdater);

            if (mGlowUpdater && mGlowUpdater->isPermanentGlowUpdater())
            {
                mGlowUpdater->setColor(color);
                mGlowUpdater->setDuration(glowDuration);
            }
            else if (mObjectRoot)
                mGlowUpdater = SceneUtil::addEnchantedGlow(mObjectRoot, mResourceSystem, color, glowDuration);
        }
    }

    void Animation::registerEquipmentGlow(SceneUtil::GlowUpdater* updater)
    {
        std::erase_if(mEquipmentGlowUpdaters, [](const auto& entry) { return !entry.valid(); });
        if (updater)
            mEquipmentGlowUpdaters.emplace_back(updater);
    }

    bool Animation::hasGlowUpdater() const
    {
        if (mGlowUpdater != nullptr)
            return true;
        return std::any_of(mEquipmentGlowUpdaters.begin(), mEquipmentGlowUpdaters.end(),
            [](const auto& entry) { return entry.valid(); });
    }

    void Animation::addExtraLight(osg::ref_ptr<osg::Group> parent, const SceneUtil::LightCommon& esmLight)
    {
        bool exterior = mPtr.isInCell() && mPtr.getCell()->getCell()->isExterior();

        mExtraLightSource = SceneUtil::addLight(parent, esmLight, Mask_Lighting, exterior);
        mExtraLightSource->setActorFade(mActorFade);
    }

    void Animation::addEffect(std::string_view model, std::string_view effectId, bool loop, std::string_view bonename,
        std::string_view texture, bool useAmbientLight, bool autoTransform, const std::optional<osg::Matrix>& transform)
    {
        if (!mObjectRoot.get())
            return;
        setRagdollSleeping(false);

        // Early out if we already have this effect
        FindVfxCallbacksVisitor visitor(effectId);
        mInsert->accept(visitor);

        for (std::vector<UpdateVfxCallback*>::iterator it = visitor.mCallbacks.begin(); it != visitor.mCallbacks.end();
             ++it)
        {
            UpdateVfxCallback* callback = *it;

            if (loop && !callback->mFinished && callback->mParams.mLoop && callback->mParams.mBoneName == bonename)
                return;
        }

        EffectParams params;
        params.mModelName = model;
        osg::ref_ptr<osg::Group> parentNode;
        if (bonename.empty())
            parentNode = mInsert;
        else
        {
            NodeMap::const_iterator found = getNodeMap().find(bonename);
            if (found == getNodeMap().end())
                throw std::runtime_error("Can't find bone " + std::string{ bonename });

            parentNode = found->second;
        }

        osg::ref_ptr<osg::MatrixTransform> trans = new osg::MatrixTransform;

        osg::Matrix finalTransform;

        if (!mPtr.getClass().isNpc() && autoTransform)
        {
            osg::Vec3f bounds(MWBase::Environment::get().getWorld()->getHalfExtents(mPtr) * 2.f);
            float scale = std::max({ bounds.x(), bounds.y(), bounds.z() / 2.f }) / 64.f;
            if (scale > 1.f)
                finalTransform = osg::Matrix::scale(scale, scale, scale);
            float offset = 0.f;
            if (bounds.z() < 128.f)
                offset = bounds.z() - 128.f;
            else if (bounds.z() < bounds.x() + bounds.y())
                offset = 128.f - bounds.z();
            if (MWBase::Environment::get().getWorld()->isFlying(mPtr))
                offset /= 20.f;

            finalTransform.setTrans(osg::Vec3f(0.f, 0.f, offset * scale));
        }

        if (transform)
        {
            finalTransform *= (*transform);
        }

        trans->setMatrix(finalTransform);

        parentNode->addChild(trans);
        if (mSkeleton && !bonename.empty())
            mSkeleton->bumpStructureVersion();

        osg::ref_ptr<osg::Node> node
            = mResourceSystem->getSceneManager()->getInstance(VFS::Path::toNormalized(model), trans);

        if (useAmbientLight)
        {
            // Morrowind has a white ambient light attached to the root VFX node of the scenegraph
            SceneUtil::configureSunAmbientOverride(osg::Vec4f(1, 1, 1, 1), node->getOrCreateStateSet());
            node->getOrCreateStateSet()->addUniform(new osg::Uniform("alpha", 1.f), osg::StateAttribute::ON);
        }

        mResourceSystem->getSceneManager()->setUpNormalsRTForStateSet(node->getOrCreateStateSet(), false);

        SceneUtil::FindMaxControllerLengthVisitor findMaxLengthVisitor;
        node->accept(findMaxLengthVisitor);

        node->setNodeMask(Mask_Effect);

        params.mMaxControllerLength = findMaxLengthVisitor.getMaxLength();
        params.mLoop = loop;
        params.mEffectId = effectId;
        params.mBoneName = bonename;
        params.mBaseOffset = trans->getMatrix().getTrans();
        if (bonename.empty() && mPtr.getClass().isActor())
        {
            const NodeMap& nodes = getNodeMap();
            osg::Node* trackBone = nullptr;
            for (const char* candidate : { "bip01 spine1", "bip01 spine", "bip01 pelvis" })
            {
                if (auto found = nodes.find(candidate); found != nodes.end())
                {
                    trackBone = found->second.get();
                    break;
                }
            }
            if (trackBone)
            {
                params.mInsertRoot = mInsert;
                params.mRagdollTrackBone = trackBone;
                params.mRagdollActive = mRagdollActive;
                params.mTrackRagdollTorso = true;
                if (!mRagdollPose)
                {
                    if (auto standing = computeNodePosInAncestor(trackBone, mInsert.get()))
                        params.mStandingTrackLocal = *standing;
                    else
                        params.mTrackRagdollTorso = false;
                }
                else
                {
                    const float halfZ = std::max(25.f, MWBase::Environment::get().getWorld()->getHalfExtents(mPtr).z());
                    params.mStandingTrackLocal = osg::Vec3f(0.f, 0.f, halfZ * 1.25f);
                    if (auto current = computeNodePosInAncestor(trackBone, mInsert.get()))
                    {
                        osg::Vec3f offset = *current - params.mStandingTrackLocal;
                        offset.z() = std::clamp(offset.z(), -50.f, 80.f);
                        finalTransform.setTrans(params.mBaseOffset + offset);
                        trans->setMatrix(finalTransform);
                    }
                }
            }
        }
        params.mAnimTime = std::make_shared<EffectAnimationTime>();
        trans->addUpdateCallback(new UpdateVfxCallback(params));

        SceneUtil::AssignControllerSourcesVisitor assignVisitor(
            std::shared_ptr<SceneUtil::ControllerSource>(params.mAnimTime));
        node->accept(assignVisitor);

        // Notify that this animation has attached magic effects
        mHasMagicEffects = true;

        overrideFirstRootTexture(VFS::Path::toNormalized(texture), mResourceSystem, *node);
    }

    void Animation::removeEffect(std::string_view effectId)
    {
        RemoveCallbackVisitor visitor(effectId, mRagdollPose);
        mInsert->accept(visitor);
        visitor.remove();
        mHasMagicEffects = visitor.mHasMagicEffects;
    }

    void Animation::removeEffects()
    {
        removeEffect("");
    }

    std::vector<std::string_view> Animation::getLoopingEffects() const
    {
        if (!mHasMagicEffects)
            return {};

        FindVfxCallbacksVisitor visitor;
        mInsert->accept(visitor);

        std::vector<std::string_view> out;

        for (std::vector<UpdateVfxCallback*>::iterator it = visitor.mCallbacks.begin(); it != visitor.mCallbacks.end();
             ++it)
        {
            UpdateVfxCallback* callback = *it;

            if (callback->mParams.mLoop && !callback->mFinished)
                out.push_back(callback->mParams.mEffectId);
        }
        return out;
    }

    void Animation::updateEffects()
    {
        // We do not need to visit scene every frame.
        // We can use a bool flag to check in spellcasting effect found.
        if (!mHasMagicEffects)
            return;

        // TODO: objects without animation still will have
        // transformation nodes with finished callbacks
        RemoveFinishedCallbackVisitor visitor;
        mInsert->accept(visitor);
        visitor.remove();
        mHasMagicEffects = visitor.mHasMagicEffects;
    }

    bool Animation::upperBodyReady() const
    {
        for (AnimStateMap::const_iterator stateiter = mStates.begin(); stateiter != mStates.end(); ++stateiter)
        {
            if (stateiter->second.mPriority.contains(int(MWMechanics::Priority_Hit))
                || stateiter->second.mPriority.contains(int(MWMechanics::Priority_Weapon))
                || stateiter->second.mPriority.contains(int(MWMechanics::Priority_Knockdown))
                || stateiter->second.mPriority.contains(int(MWMechanics::Priority_Death)))
                return false;
        }
        return true;
    }

    const osg::Node* Animation::getNode(std::string_view name) const
    {
        NodeMap::const_iterator found = getNodeMap().find(name);
        if (found == getNodeMap().end())
            return nullptr;
        else
            return found->second;
    }

    bool Animation::hasNodeReadOnly(std::string_view name) const
    {
        if (!mNodeMapCreated.load(std::memory_order_acquire))
            return false;
        std::lock_guard<std::mutex> lock(mNodeMapMutex);
        if (!mNodeMapCreated.load(std::memory_order_relaxed))
            return false;
        return mNodeMap.find(name) != mNodeMap.end();
    }

    std::optional<osg::Matrixf> Animation::getNodeWorldTransform(std::string_view name) const
    {
        const auto& nodes = getNodeMap();
        const auto found = nodes.find(name);
        if (found == nodes.end())
            return std::nullopt;

        // Head tracking uses only the first parental path. OSG visits
        // parents in order, including masked nodes. Follow that chain without
        // allocating paths for the other cameras sharing the scene.
        osg::NodePath path;
        path.reserve(24);
        for (osg::Node* node = found->second.get(); node; node = node->getNumParents() ? node->getParent(0) : nullptr)
            path.push_back(node);
        std::reverse(path.begin(), path.end());
        return osg::computeLocalToWorld(path);
    }

    std::optional<osg::Matrixf> Animation::getHeadWorldTransform() const
    {
        if (std::optional<osg::Matrixf> transform = getNodeWorldTransform("Head"))
            return transform;
        return getNodeWorldTransform("Bip01 Head");
    }

    void Animation::setAlpha(float actorFade, float alpha)
    {
        if ((alpha == mAlpha && actorFade == mActorFade) || !mObjectRoot)
            return;
        if (mCorpseBatcher && hasCorpseRegistration())
            mCorpseBatcher->unbake(mPtr.mRef);
        mAlpha = alpha;
        mActorFade = actorFade;

        // TODO: we use it to fade actors away too, but it would be nice to have a dithering shader instead.
        if (mAlpha != 1.f || mActorFade != 1.f)
        {
            if (mTransparencyUpdater == nullptr)
            {
                mTransparencyUpdater = new TransparencyUpdater(actorFade, alpha);
                mObjectRoot->addCullCallback(mTransparencyUpdater);
            }
            else
                mTransparencyUpdater->setAlpha(actorFade, alpha);
        }
        else
        {
            mObjectRoot->removeCullCallback(mTransparencyUpdater);
            mTransparencyUpdater = nullptr;
        }
        if (mExtraLightSource)
            mExtraLightSource->setActorFade(actorFade);
    }

    void Animation::setLightEffect(float effect)
    {
        if (effect == 0)
        {
            if (mGlowLight)
            {
                mInsert->removeChild(mGlowLight);
                mGlowLight = nullptr;
            }
        }
        else
        {
            // 1 pt of Light magnitude corresponds to 1 foot of radius
            float radius = effect * std::ceil(Constants::UnitsPerFoot);
            // Arbitrary multiplier used to make the obvious cut-off less obvious
            float cutoffMult = 3;

            if (!mGlowLight || (radius * cutoffMult) != mGlowLight->getRadius())
            {
                if (mGlowLight)
                {
                    mInsert->removeChild(mGlowLight);
                    mGlowLight = nullptr;
                }

                SceneUtil::Light light;
                light.setDiffuse(osg::Vec4f(0, 0, 0, 0));
                light.setSpecular(osg::Vec4f(0, 0, 0, 0));
                light.setAmbient(osg::Vec4f(1.5f, 1.5f, 1.5f, 1.f));

                bool isExterior = mPtr.isInCell() && mPtr.getCell()->getCell()->isExterior();
                SceneUtil::configureLight(light, radius, isExterior);

                mGlowLight = new SceneUtil::LightSource;
                mGlowLight->setNodeMask(Mask_Lighting);
                mInsert->addChild(mGlowLight);
                mGlowLight->setLight(light);
            }

            mGlowLight->setRadius(radius * cutoffMult);
        }
    }

    void Animation::updateRotationControllers()
    {
        const float epsilon = 0.001f;
        float yawOffset = 0;
        if (mRootController)
        {
            bool enable = std::abs(mLegsYawRadians) > epsilon || std::abs(mBodyPitchRadians) > epsilon;
            mRootController->setEnabled(enable);
            if (enable)
            {
                osg::Quat legYaw = osg::Quat(mLegsYawRadians, osg::Vec3f(0, 0, 1));
                mRootController->setRotate(legYaw * osg::Quat(mBodyPitchRadians, osg::Vec3f(1, 0, 0)));
                yawOffset = mLegsYawRadians;
            }
        }
        if (mSpineController)
        {
            float yaw = mUpperBodyYawRadians - yawOffset;
            bool enable = std::abs(yaw) > epsilon;
            mSpineController->setEnabled(enable);
            if (enable)
            {
                mSpineController->setRotate(osg::Quat(yaw, osg::Vec3f(0, 0, 1)));
                yawOffset = mUpperBodyYawRadians;
            }
        }
        if (mHeadController)
        {
            float yaw = mHeadYawRadians - yawOffset;
            bool enable = (std::abs(mHeadPitchRadians) > epsilon || std::abs(yaw) > epsilon);
            mHeadController->setEnabled(enable);
            if (enable)
                mHeadController->setRotate(
                    osg::Quat(mHeadPitchRadians, osg::Vec3f(1, 0, 0)) * osg::Quat(yaw, osg::Vec3f(0, 0, 1)));
        }
    }

    void Animation::addControllers()
    {
        mHeadController = addRotateController("bip01 head");
        mSpineController = addRotateController("bip01 spine1");
        mRootController = addRotateController("bip01");
        if (!mPtr.isEmpty() && mPtr != MWBase::Environment::get().getWorld()->getPlayerPtr() && (mPtr.getClass().isNpc() || mCreatureMelee))
            updateRotationControllers();
    }

    osg::ref_ptr<RotateController> Animation::addRotateController(std::string_view bone)
    {
        auto iter = getNodeMap().find(bone);
        if (iter == getNodeMap().end())
            return nullptr;
        osg::MatrixTransform* node = iter->second;

        bool foundKeyframeCtrl = false;
        osg::Callback* cb = node->getUpdateCallback();
        while (cb)
        {
            if (dynamic_cast<NifAnimBlendController*>(cb) || dynamic_cast<BoneAnimBlendController*>(cb)
                || dynamic_cast<SceneUtil::KeyframeController*>(cb))
            {
                foundKeyframeCtrl = true;
                break;
            }
            cb = cb->getNestedCallback();
        }
        // Note: AnimBlendController also does the reset so if one is present - we should add the rotation node
        // Without KeyframeController the orientation will not be reseted each frame, so
        // RotateController shouldn't be used for such nodes.
        if (!foundKeyframeCtrl)
        {
            auto* nif = dynamic_cast<NifOsg::MatrixTransform*>(node);
            if (bone != "bip01" || !nif || !mNpcRootBindRotation || !usesNpcCombatPoseHistory())
                return nullptr;
            if (!mUnkeyedNpcRoot)
                mUnkeyedNpcRoot = new UnkeyedNpcRoot(*mNpcRootBindRotation, nif->mRotationScale);
            node->addUpdateCallback(mUnkeyedNpcRoot);
            mActiveControllers.emplace_back(node, mUnkeyedNpcRoot);
        }
        else if (bone == "bip01")
            mUnkeyedNpcRoot = nullptr;

        osg::ref_ptr<RotateController> controller(new RotateController(mObjectRoot.get()));
        node->addUpdateCallback(controller);
        mActiveControllers.emplace_back(node, controller);
        return controller;
    }

    void Animation::setHeadPitch(float pitchRadians)
    {
        mHeadPitchRadians = pitchRadians;
    }

    void Animation::setHeadYaw(float yawRadians)
    {
        mHeadYawRadians = yawRadians;
    }

    float Animation::getHeadPitch() const
    {
        return mHeadPitchRadians;
    }

    float Animation::getHeadYaw() const
    {
        return mHeadYawRadians;
    }

    void Animation::removeFromScene()
    {
        // Only the scene owner may touch the batch registry. Destruction can run in UnrefQueue.
        if (mCorpseBatcher)
            mCorpseBatcher->unbake(mPtr.mRef);
        removeStuckProjectiles();
        removeFromSceneImpl();
    }

    void Animation::removeFromSceneImpl()
    {
        if (mInsert != nullptr)
        {
            if (mGlowLight != nullptr)
                mInsert->removeChild(mGlowLight);

            if (mObjectRoot != nullptr)
                mInsert->removeChild(mObjectRoot);
        }
        mGlowLight = nullptr;
        mObjectRoot = nullptr;
    }

    void Animation::animationEnded(AnimState& state) const
    {
        if (MWBase::LuaManager* const luaManager = MWBase::Environment::get().getLuaManager())
            luaManager->animationEnded(
                mPtr, state.mGroupname, state.getTime(), state.getCompletion(), state.mStartKey, state.mStopKey);
    }

    MWWorld::MovementDirectionFlags Animation::getSupportedMovementDirections(
        std::span<const std::string_view> prefixes) const
    {
        MWWorld::MovementDirectionFlags result = 0;
        for (const std::string_view prefix : prefixes)
        {
            auto it = std::find_if(mSupportedDirections.begin(), mSupportedDirections.end(),
                [prefix](const auto& direction) { return direction.first == prefix; });
            if (it == mSupportedDirections.end())
            {
                mSupportedDirections.emplace_back(prefix, 0);
                it = mSupportedDirections.end() - 1;
                for (const std::string_view animation : mSupportedAnimations)
                {
                    if (!animation.starts_with(prefix))
                        continue;
                    if (animation.ends_with("forward"))
                        it->second |= MWWorld::MovementDirectionFlag_Forward;
                    else if (animation.ends_with("back"))
                        it->second |= MWWorld::MovementDirectionFlag_Back;
                    else if (animation.ends_with("left"))
                        it->second |= MWWorld::MovementDirectionFlag_Left;
                    else if (animation.ends_with("right"))
                        it->second |= MWWorld::MovementDirectionFlag_Right;
                }
            }
            result |= it->second;
        }
        return result;
    }

    // ------------------------------------------------------

    float Animation::AnimationTime::getValue(osg::NodeVisitor*)
    {
        if (mTimePtr)
            return *mTimePtr;
        return 0.f;
    }

    float EffectAnimationTime::getValue(osg::NodeVisitor*)
    {
        return mTime;
    }

    void EffectAnimationTime::addTime(float duration)
    {
        mTime += duration;
    }

    void EffectAnimationTime::resetTime(float time)
    {
        mTime = time;
    }

    float EffectAnimationTime::getTime() const
    {
        return mTime;
    }

    // --------------------------------------------------------------------------------

    ObjectAnimation::ObjectAnimation(const MWWorld::Ptr& ptr, const std::string& model,
        Resource::ResourceSystem* resourceSystem, bool animated, bool allowLight)
        : Animation(ptr, osg::ref_ptr<osg::Group>(ptr.getRefData().getBaseNode()), resourceSystem)
    {
        const auto* released = ptr.getRefData().getReleasedEquipment();
        if (released || !model.empty())
        {
            osg::ref_ptr<osg::Group> snapshot;
            if (released)
            {
                try
                {
                    setObjectRoot(released->mModel, false, false, false);
                    snapshot = restoreReleasedEquipment(*mObjectRoot, *released, ptr, allowLight);
                }
                catch (const std::runtime_error& error)
                {
                    if (!released->mFromSave || model.empty())
                        throw;
                    ESM::SaveRecovery::discard(error.what());
                    ptr.getRefData().setReleasedEquipment(nullptr);
                    released = nullptr;
                }
            }
            if (!released)
                setObjectRoot(model, false, false, false);
            else
            {
                mInsert->removeChild(mObjectRoot);
                mObjectRoot = std::move(snapshot);
                mSkeleton = nullptr;
                {
                    std::lock_guard<std::mutex> lock(mNodeMapMutex);
                    mNodeMap.clear();
                    mNodeMapCreated.store(false, std::memory_order_release);
                }
                if (mLightListCallback)
                    mObjectRoot->addCullCallback(mLightListCallback);
                mInsert->addChild(mObjectRoot);
            }
            if (animated && !released)
                addAnimSource(model, model);

            if (!ptr.getClass().getEnchantment(ptr).empty())
                mGlowUpdater = SceneUtil::addEnchantedGlow(
                    mObjectRoot, mResourceSystem, ptr.getClass().getEnchantmentColor(ptr));
        }
        if (ptr.getType() == ESM::Light::sRecordId && allowLight)
            addExtraLight(getOrCreateObjectRoot(), SceneUtil::LightCommon(*ptr.get<ESM::Light>()->mBase));
        if (ptr.getType() == ESM4::Light::sRecordId && allowLight)
            addExtraLight(getOrCreateObjectRoot(), SceneUtil::LightCommon(*ptr.get<ESM4::Light>()->mBase));

        if (!allowLight && mObjectRoot)
        {
            RemoveParticlesVisitor visitor;
            mObjectRoot->accept(visitor);
            visitor.remove();
        }

        if (Settings::game().mDayNightSwitches && SceneUtil::hasUserDescription(mObjectRoot, Constants::NightDayLabel))
        {
            AddSwitchCallbacksVisitor visitor;
            mObjectRoot->accept(visitor);
        }

        if (Settings::game().mGraphicHerbalism && ptr.getRefData().getCustomData() != nullptr
            && ObjectAnimation::canBeHarvested())
        {
            harvest(ptr);
        }
    }

    void ObjectAnimation::harvest(const MWWorld::Ptr& ptr)
    {
        const MWWorld::ContainerStore& store = ptr.getClass().getContainerStore(ptr);
        if (!store.hasVisibleItems())
        {
            HarvestVisitor visitor;
            mObjectRoot->accept(visitor);
        }
    }

    bool ObjectAnimation::canBeHarvested() const
    {
        if (mPtr.getType() != ESM::Container::sRecordId)
            return false;

        const MWWorld::LiveCellRef<ESM::Container>* ref = mPtr.get<ESM::Container>();
        if (!(ref->mBase->mFlags & ESM::Container::Organic))
            return false;

        return SceneUtil::hasUserDescription(mObjectRoot, Constants::HerbalismLabel);
    }

    // ------------------------------

    namespace
    {
        void markAncestorSkeletonDirty(osg::Node* node)
        {
            osg::Node* cur = node;
            while (cur && cur->getNumParents() > 0)
            {
                osg::Group* parent = cur->getParent(0);
                if (auto* skel = dynamic_cast<SceneUtil::Skeleton*>(parent))
                {
                    skel->markDirty();
                    return;
                }
                cur = parent;
            }
        }
    }

    PartHolder::PartHolder(osg::ref_ptr<osg::Node> node, VFS::Path::NormalizedView model)
        : mNode(std::move(node))
        , mModel(model)
    {
        markAncestorSkeletonDirty(mNode.get());
    }

    PartHolder::~PartHolder()
    {
        if (mNode.get() && !mNode->getNumParents())
            Log(Debug::Verbose) << "Part \"" << mNode->getName() << "\" has no parents";

        if (mNode.get() && mNode->getNumParents())
        {
            if (mNode->getNumParents() > 1)
                Log(Debug::Verbose) << "Part \"" << mNode->getName() << "\" has multiple (" << mNode->getNumParents()
                                    << ") parents";
            osg::Group* parent = mNode->getParent(0);
            markAncestorSkeletonDirty(mNode.get());
            parent->removeChild(mNode);
        }
    }

    float Animation::AnimState::getCompletion() const
    {
        if (mStopTime > mStartTime)
            return (getTime() - mStartTime) / (mStopTime - mStartTime);
        else
            return mPlaying ? 0.0f : 1.0f;
    }
}
