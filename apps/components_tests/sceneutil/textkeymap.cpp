#include <components/sceneutil/textkeymap.hpp>

#include <gtest/gtest.h>
#include <iterator>

namespace
{
    TEST(TextKeyMapTest, prefix_matches_the_first_marker_in_playback_order)
    {
        SceneUtil::TextKeyMap keys;
        keys.emplace(3.f, "attack: hit");
        keys.emplace(1.f, "attack: hit left");
        keys.emplace(2.f, "attack: hit");
        keys.emplace(0.f, "attack: hold");

        EXPECT_EQ(keys.firstTimeWithPrefix("attack: hit"), 1.f);
        EXPECT_EQ(keys.firstTimeWithPrefix("attack: h"), 0.f);
        EXPECT_EQ(keys.firstTimeWithPrefix("att"), 0.f);
        EXPECT_TRUE(keys.hasPrefix("attack: hit l"));
        EXPECT_FALSE(keys.hasPrefix("attack: hit right"));
        EXPECT_FALSE(keys.firstTimeWithPrefix("attack: hit right"));
    }

    TEST(TextKeyMapTest, duplicate_markers_are_kept_and_copies_are_independent)
    {
        SceneUtil::TextKeyMap keys;
        keys.emplace(4.f, "sound: step");
        keys.emplace(2.f, "sound: step");
        keys.emplace(6.f, "sound: step");
        auto copy = keys;
        copy.emplace(1.f, "sound: step");

        EXPECT_EQ(keys.firstTimeWithPrefix("sound: step"), 2.f);
        EXPECT_EQ(copy.firstTimeWithPrefix("sound: step"), 1.f);
        EXPECT_EQ(std::distance(keys.begin(), keys.end()), 3);
    }

    TEST(TextKeyMapTest, empty_prefix_and_ungrouped_keys_follow_the_time_map)
    {
        SceneUtil::TextKeyMap keys;
        EXPECT_FALSE(keys.hasPrefix(""));
        EXPECT_FALSE(keys.firstTimeWithPrefix(""));
        keys.emplace(-1.f, "start");
        keys.emplace(0.f, "stop");
        EXPECT_TRUE(keys.hasPrefix(""));
        EXPECT_EQ(keys.firstTimeWithPrefix(""), -1.f);
        EXPECT_EQ(keys.firstTimeWithPrefix("sta"), -1.f);
        EXPECT_FALSE(keys.hasPrefix("start: "));
    }
}
