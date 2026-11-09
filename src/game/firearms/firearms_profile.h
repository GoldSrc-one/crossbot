#pragma once

#include "../hldm/hldm_profile.h"

class CFirearmsProfile : public CHLDMProfile
{
public:
	bool PreThink(edict_t *pEdict) const override;
	void ApplyAddArg(int iGame, edict_t *pEdict, const char *arg, char *out,
		unsigned int size) const override;
};
