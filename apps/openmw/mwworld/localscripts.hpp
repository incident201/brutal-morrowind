#ifndef GAME_MWWORLD_LOCALSCRIPTS_H
#define GAME_MWWORLD_LOCALSCRIPTS_H

#include <list>
#include <string>
#include <unordered_map>

#include "ptr.hpp"

namespace MWWorld
{
    class ESMStore;
    class CellStore;
    class RefData;

    /// \brief List of active local scripts
    class LocalScripts
    {
        using ScriptList = std::list<std::pair<ESM::RefId, Ptr>>;
        ScriptList mScripts;
        ScriptList::iterator mIter;
        std::unordered_map<const MWWorld::CellRef*, ScriptList::iterator> mIndex;
        const MWWorld::CellRef* mExecuting = nullptr;
        const MWWorld::ESMStore& mStore;

    public:
        LocalScripts(const MWWorld::ESMStore& store);

        void startIteration();
        ///< Set the iterator to the begin of the script list.

        bool getNext(std::pair<ESM::RefId, Ptr>& script);
        ///< Get next local script whose automatic execution is enabled.
        /// @return Did we get a script?

        void add(const ESM::RefId& scriptName, const Ptr& ptr);
        ///< Add script to collection of active local scripts.

        void addCell(CellStore* cell);
        ///< Add all local scripts in a cell.

        void clear();
        ///< Clear active local scripts collection.

        void clearCell(CellStore* cell);
        ///< Remove all scripts belonging to \a cell.

        void remove(const MWWorld::CellRef* ref);

        void remove(const Ptr& ptr);
        ///< Remove script for given reference (ignored if reference does not have a script listed).

        bool isRunning(const ESM::RefId&, const Ptr&) const;
        ///< Is the local script registered for an active object and not paused?

        struct ExecutingScope
        {
            LocalScripts& mScripts;
            const MWWorld::CellRef* mPrevious;
            ExecutingScope(LocalScripts& scripts, const MWWorld::CellRef* ref)
                : mScripts(scripts)
                , mPrevious(scripts.mExecuting)
            {
                mScripts.mExecuting = ref;
            }
            ~ExecutingScope() { mScripts.mExecuting = mPrevious; }
            ExecutingScope(const ExecutingScope&) = delete;
            ExecutingScope& operator=(const ExecutingScope&) = delete;
        };

        void setExecuting(const MWWorld::CellRef* ref) { mExecuting = ref; }
        bool isExecuting(const MWWorld::CellRef* ref) const { return ref != nullptr && mExecuting == ref; }
    };
}

#endif
