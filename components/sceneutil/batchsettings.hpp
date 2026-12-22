#ifndef OPENMW_SCENEUTIL_BATCHSETTINGS_H
#define OPENMW_SCENEUTIL_BATCHSETTINGS_H

namespace SceneUtil
{
    enum class BatchFallback
    {
        Position,
        Normal,
        Color,
        ExtraAttribute,
        TexCoord,
        Primitive,
        Index,
        Empty,
        Material,
        Snapshot,
        RigidSlot,
        WorldSlot,
        SkinBinding,
        SkinSlot,
        RigidStream,
    };

    // Log the first occurrence of each reason, never per object or frame.
    void reportBatchFallback(BatchFallback reason);

    // Fixed for the lifetime of the scene. Changing modes requires a fresh process
    // because original nodes, masks and drawables are registered at insertion time.
    struct BatchSettings
    {
        bool sleeping;
        bool rigid;
        bool skin;
        bool worldSkin;
        bool skeletonFastPath;
        bool shadowCullCapture;
        bool waterReflectionCull;
        bool waterOcclusionQuery;

        static const BatchSettings& get();
    };
}

#endif
