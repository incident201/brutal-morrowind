#ifndef MWLUA_OBJECTBINDINGS_H
#define MWLUA_OBJECTBINDINGS_H

#include <functional>

namespace MWLua
{
    struct Context;
    class GObject;

    std::function<void()> prepareMoveInto(const GObject& item, const GObject& destination);

    void initObjectBindingsForLocalScripts(const Context& context);
    void initObjectBindingsForGlobalScripts(const Context& context);
}

#endif // MWLUA_OBJECTBINDINGS_H
