#pragma once

#include "../hldm/hldm_profile.h"
#include "tfc_weapons.h"

class CTFCProfile : public CHLDMProfile
{
public:
	bool PreThink(edict_t *pEdict) const override;

	bool OffhandRead(edict_t *pEdict, int slot, OffhandInfo &out) const override;
	const char *OffhandCommand(int slot, bool prime) const override;
	bool OffhandPrimed(edict_t *pEdict) const override;
	const char *HazardEntity() const override;
	bool AbilityRun(CBot &bot, const Nav::NavMesh &mesh) const override;
	int Abilities(const AbilityInfo *&list) const override;
	bool StartAbility(CBot &bot, const char *name, const char *arg, edict_t *target) const override;
	bool AbilityArg(const char *name, const char *value, char *out, size_t size) const override;
	void RefreshWorld() const override;
	bool Disguised(edict_t *pEdict) const override;
	bool HoldFire(const CBot &bot) const override;
	bool AirWide(edict_t *player, int id, void *, float) const override
	{
		return id == TFC_SNIPERRIFLE && player && (player->v.flags & FL_ONGROUND) == 0;
	}
	bool ItemUsable(edict_t *player, edict_t *item) const override;
	float ItemWorth(edict_t *player, edict_t *item, float ammoNeed) const override;
	float ItemRespawnIn(edict_t *item, ItemKind kind) const override;
	bool Fortifies(edict_t *pEdict) const override;
	bool CanDetpack(edict_t *pEdict) const override;
	void NoteSound(edict_t *src, const char *sample) const override;
	void Patients(edict_t *medic, std::vector<edict_t *> &out) const override;

	ItemKind ClassifyItem(edict_t *ent) const override;
	float ChargerFullValue(ItemKind kind) const override;
	float ChargerValue(ItemKind kind, edict_t *pEdict) const override;

	const WeaponSpec *GetWeaponSpec(int id) const override;
	int WeaponSlotCount() const override;
	const WeaponSpec *WeaponSlot(int slot) const override;
	bool ReadInventory(edict_t *player, BotInventory &out) const override;

	void ApplyAddArg(int iGame, edict_t *pEdict, const char *arg, char *out,
		unsigned int size) const override;
};
