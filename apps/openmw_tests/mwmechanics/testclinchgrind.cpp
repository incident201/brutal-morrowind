#include <gtest/gtest.h>

#include <apps/openmw/mwmechanics/clinchgrind.hpp>
#include <apps/openmw/mwsound/sound.hpp>

namespace
{
    using MWMechanics::ClinchGrind;
    using Action = ClinchGrind::Action;

    TEST(BrutalClinchGrind, MenusResumeTheSameSourceAndEndFadesOnce)
    {
        ClinchGrind grind;
        EXPECT_EQ(grind.update(true, 0.f, 1.f), Action::None);
        EXPECT_EQ(grind.update(false, 0.f, 1.f), Action::Start);
        EXPECT_EQ(grind.update(false, .1f, 1.f), Action::None);
        EXPECT_EQ(grind.update(true, .1f, 1.f), Action::Pause);
        EXPECT_EQ(grind.update(true, .1f, 1.f), Action::None);
        EXPECT_EQ(grind.update(false, .2f, 1.f), Action::Resume);
        EXPECT_EQ(grind.update(false, 1.f, 1.f), Action::Fade);
        EXPECT_EQ(grind.stop(), Action::None);
    }

    TEST(BrutalClinchGrind, DeadlineAndCancellationKeepPausedSourceSilent)
    {
        ClinchGrind grind;
        EXPECT_EQ(grind.update(false, 0.f, 1.f), Action::Start);
        EXPECT_EQ(grind.update(true, .99f, 1.f), Action::Pause);
        EXPECT_EQ(grind.update(false, 1.f, 1.f), Action::Stop);
        EXPECT_EQ(grind.update(false, 0.f, 1.f), Action::Start);
        EXPECT_EQ(grind.update(true, .1f, 1.f), Action::Pause);
        EXPECT_EQ(grind.stop(), Action::Stop);
    }

    TEST(BrutalClinchGrind, PerSourcePausePreservesParametersAndResetsOnReuse)
    {
        MWSound::Sound sound;
        MWSound::SoundParams params;
        params.mVolume = .65f;
        params.mPitch = .96f;
        sound.init(params);
        EXPECT_FALSE(sound.isPaused());
        sound.setPaused(true);
        EXPECT_TRUE(sound.isPaused());
        sound.setPaused(false);
        EXPECT_FLOAT_EQ(sound.getRealVolume(), .65f);
        EXPECT_FLOAT_EQ(sound.getPitch(), .96f);
        sound.setPaused(true);
        sound.init({});
        EXPECT_FALSE(sound.isPaused());
    }
}
