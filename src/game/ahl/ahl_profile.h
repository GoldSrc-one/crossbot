#pragma once

#include "../hldm/hldm_profile.h"

class CAHLProfile : public CHLDMProfile
{
public:
	bool ReadInventory(edict_t *player, BotInventory &out) const override;
};
