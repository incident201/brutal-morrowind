#include "soulgemdialog.hpp"

#include <utility>

#include "../mwbase/environment.hpp"
#include "../mwbase/windowmanager.hpp"

#include "messagebox.hpp"

namespace MWGui
{

    void SoulgemDialog::show(const MWWorld::Ptr& soulgem)
    {
        mSoulgem = soulgem;
        std::vector<std::string> buttons;
        buttons.emplace_back("#{sRechargeEnchantment}");
        buttons.emplace_back("#{sMake Enchantment}");
        mManager->createInteractiveMessageBox("#{sDoYouWantTo}", buttons);
        mManager->eventButtonPressed += MyGUI::newDelegate(this, &SoulgemDialog::onButtonPressed);
    }

    void SoulgemDialog::onButtonPressed(int button)
    {
        const MWWorld::Ptr soulgem = std::exchange(mSoulgem, MWWorld::Ptr());
        if (soulgem.isEmpty())
            return;
        if (button == 0)
        {
            MWBase::Environment::get().getWindowManager()->pushGuiMode(GM_Recharge, soulgem);
        }
        else
        {
            MWBase::Environment::get().getWindowManager()->pushGuiMode(GM_Enchanting, soulgem);
        }
    }

}
