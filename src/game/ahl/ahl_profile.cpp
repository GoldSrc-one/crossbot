#include <extdll.h>
#include <meta_api.h>

#include <string.h>

#include "../../bot/bot_weapons.h"
#include "../crossplay.h"
#include "../ent_handle.h"
#include "../gamedata.h"
#include "../weapon_spec.h"
#include "ahl_profile.h"

namespace
{
	constexpr int kMaxListItems = 64;

	edict_t *ListEdict(edict_t *player, void *item)
	{
		entvars_t *pev = GameData::Peek<entvars_t *>(item, g_offsets->pev);
		edict_t *ent = pev ? pev->pContainingEntity : nullptr;
		if (!ent || ent->free || CBotPrivateData(ent) != item)
			GameData::Fatal("an item in the inventory list of %s does not point back at its edict", CBotPlayerNameOf(player));
		return ent;
	}
}

bool CAHLProfile::ReadInventory(edict_t *player, BotInventory &out) const
{
	void *priv = CBotPrivateData(player);
	out.nextAttack = GameData::Peek<float>(priv, g_offsets->mon_flNextAttack);
	void *active = GameData::Peek<void *>(priv, g_offsets->plr_pActiveItem);

	struct Pickup
	{
		const char *classname;
		int quantity;
	};
	Pickup ammo[kMaxListItems];
	int ammoCount = 0;

	void *item = GameData::Peek<void *>(priv, g_offsets->item_pNext);
	for (int guard = 0; item && guard < kMaxListItems; ++guard)
	{
		edict_t *ent = ListEdict(player, item);
		const char *classname = CBotClassOf(ent);
		int quantity = GameData::Peek<int>(item, g_offsets->wpn_iClip);

		if (strncmp(classname, "weapon_", 7) == 0 && out.count < kMaxBotWeapons)
		{
			BotWeapon &w = out.weapons[out.count];
			w.ent = ent;
			w.priv = item;
			w.id = GameData::Peek<int>(item, g_offsets->item_iId);
			w.clip = quantity;
			w.primaryAmmoType = out.count;
			w.nextPrimaryAttack = GameData::Peek<float>(item, g_offsets->wpn_flNextPrimaryAttack);
			w.nextSecondaryAttack = GameData::Peek<float>(item, g_offsets->wpn_flNextSecondaryAttack);
			if (item == active)
				out.activeIndex = out.count;
			++out.count;
		}
		else if (strncmp(classname, "ammo_", 5) == 0)
		{
			ammo[ammoCount++] = { classname, quantity };
		}

		item = GameData::Peek<void *>(item, g_offsets->item_pNext);
	}

	for (int i = 0; i < out.count; ++i)
	{
		const char *pickup = AmmoEntity(out.weapons[i].id, AMMO_CLIP);
		for (int k = 0; pickup && k < ammoCount; ++k)
		{
			if (strcmp(ammo[k].classname, pickup) == 0)
				out.ammo[i] += ammo[k].quantity;
		}
	}
	return true;
}
