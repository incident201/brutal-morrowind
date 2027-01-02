if (NOT DEFINED OPENMW_RESOURCES_ROOT)
    return()
endif()

# The Brutal Morrowind scripts, translations, post-processing shaders and
# textures. They go into vfs-mw next to OpenMW's own game scripts, and their
# script list is appended to builtin.omwscripts (see files/data-mw), so the
# mod is always loaded. Each feature has its own switch in the mod settings.
set(BRUTAL_DATA_FILES
    animations/brutal_fp/brutal_grab_weapon.kf
    animations/brutal_fp/brutal_grab_weapon.yaml
    animations/brutal_fp/brutal_throw_weapon.kf
    animations/brutal_fp/brutal_throw_weapon.yaml
    animations/brutal_fp/idlestorm.kf
    animations/brutal_fp/idlestorm.yaml
    animations/brutal_fp_shield/brutal_sword_wipe.kf
    animations/brutal_fp_shield/brutal_sword_wipe.yaml
    animations/brutal_strikes/axe.kf
    animations/brutal_strikes/axe.yaml
    animations/brutal_strikes/claymore.kf
    animations/brutal_strikes/claymore.yaml
    animations/brutal_strikes/halberd.kf
    animations/brutal_strikes/halberd.yaml
    animations/brutal_strikes/halberd_carry.kf
    animations/brutal_strikes/halberd_carry.yaml
    animations/brutal_strikes/hammer.kf
    animations/brutal_strikes/hammer.yaml
    animations/brutal_strikes/shortblade.kf
    animations/brutal_strikes/shortblade.yaml
    l10n/BrutalMorrowind/en.yaml
    l10n/BrutalMorrowind/ru.yaml
    scripts/brutal_morrowind/actor.lua
    scripts/brutal_morrowind/adrenaline.lua
    scripts/brutal_morrowind/adrenaline_fx.lua
    scripts/brutal_morrowind/adrenaline_time.lua
    scripts/brutal_morrowind/adrenaline_ui.lua
    scripts/brutal_morrowind/clinch.lua
    scripts/brutal_morrowind/camera_motion.lua
    scripts/brutal_morrowind/clinch_fx.lua
    scripts/brutal_morrowind/combat_effects.lua
    scripts/brutal_morrowind/config.lua
    scripts/brutal_morrowind/decapitation.lua
    scripts/brutal_morrowind/effects_global.lua
    scripts/brutal_morrowind/exhaustion_fx.lua
    scripts/brutal_morrowind/feedback_player.lua
    scripts/brutal_morrowind/global.lua
    scripts/brutal_morrowind/hra_compat.lua
    scripts/brutal_morrowind/hra_flinch.lua
    scripts/brutal_morrowind/hra_stagger.lua
    scripts/brutal_morrowind/input_bindings.lua
    scripts/brutal_morrowind/kick_global.lua
    scripts/brutal_morrowind/material_util.lua
    scripts/brutal_morrowind/mercy_compat.lua
    scripts/brutal_morrowind/native_impulse.lua
    scripts/brutal_morrowind/ngarde_compat_global.lua
    scripts/brutal_morrowind/ngarde_compat_player.lua
    scripts/brutal_morrowind/ttk_compat_global.lua
    scripts/brutal_morrowind/ttk_compat_player.lua
    scripts/brutal_morrowind/quickloot_compat_global.lua
    scripts/brutal_morrowind/quickloot_compat_player.lua
    scripts/brutal_morrowind/object_grab.lua
    scripts/brutal_morrowind/player.lua
    scripts/brutal_morrowind/pm_bw_global.lua
    scripts/brutal_morrowind/pm_bw_npc.lua
    scripts/brutal_morrowind/pm_bw_player.lua
    scripts/brutal_morrowind/pm_compat_global.lua
    scripts/brutal_morrowind/pm_compat_local.lua
    scripts/brutal_morrowind/pm_wc_actor.lua
    scripts/brutal_morrowind/pm_wc_global.lua
    scripts/brutal_morrowind/pm_wc_player.lua
    scripts/brutal_morrowind/ragdoll_global.lua
    scripts/brutal_morrowind/ragdoll_local.lua
    scripts/brutal_morrowind/reanimation_api.lua
    scripts/brutal_morrowind/reanimation_compat.lua
    scripts/brutal_morrowind/reanimation_overrides.lua
    scripts/brutal_morrowind/settings.lua
    scripts/brutal_morrowind/settings_menu.lua
    scripts/brutal_morrowind/settings_player.lua
    scripts/brutal_morrowind/slide.lua
    scripts/brutal_morrowind/slide_speed_fx.lua
    scripts/brutal_morrowind/stamina.lua
    shaders/brutal_adrenaline.omwfx
    shaders/brutal_clinch_blur.omwfx
    shaders/brutal_exhaustion.omwfx
    shaders/brutal_slide_speed.omwfx
    textures/brutal_sparks/spark_cluster.png
    textures/brutal_sparks/spark_ember.png
    textures/brutal_sparks/spark_flash.png
    textures/brutal_sparks/spark_needle.png
    textures/brutal_sparks/spark_streak.png
)

foreach (f ${BRUTAL_DATA_FILES})
    copy_resource_file("${CMAKE_CURRENT_SOURCE_DIR}/${f}" "${OPENMW_RESOURCES_ROOT}" "resources/vfs-mw/${f}")
endforeach (f)
