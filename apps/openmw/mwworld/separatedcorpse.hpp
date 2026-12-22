#ifndef OPENMW_MWWORLD_SEPARATEDCORPSE_H
#define OPENMW_MWWORLD_SEPARATEDCORPSE_H

#include <array>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <components/esm/defs.hpp>
#include <components/esm/formid.hpp>
#include <components/esm/refid.hpp>

namespace ESM
{
    class ESMWriter;
    class ESMReader;
}

namespace MWWorld
{
    // There is always one actor and one inventory in its original CellStore.
    // Only the locations of islands separated from that actor are overrides.
    struct SeparatedCorpse
    {
        static constexpr auto sRecord = ESM::esm3Recname("BFRG");

        ESM::RefId ownerCell;
        std::map<unsigned, ESM::RefId> destinations;
        unsigned limbs = 0;
        std::string layout;
        std::string headCut;
        std::string assemblyPose;
        // A position in each island's own cell, followed by its quaternion.
        // Cell origins may be further apart than the range of an LSP1 offset.
        struct Body
        {
            std::array<float, 7> pose{};
            // Only active dynamics have a linear and angular velocity.
            // A carried part has a kinematic grip, not a throw in progress.
            std::optional<std::array<float, 6>> motion;
        };
        std::vector<Body> bodies;

        void save(ESM::ESMWriter& writer, ESM::FormId id) const;
        std::optional<ESM::FormId> load(ESM::ESMReader& reader);

        // Local Lua save. The same geometry is used for inter-cell BFRG
        // records, but those need absolute poses in several different cells.
        std::string localPose;
        std::string encodeLocal() const;
        static std::optional<SeparatedCorpse> decodeLocal(std::string_view bytes);

        // Transient state during cell streaming. The display has no Actor
        // controller or new reference in the destination CellStore.
        bool displayOnly = false;
        bool eraseOnRestore = false;
        unsigned resumeGrip = 0;
    };
}

#endif
