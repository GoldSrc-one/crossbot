#pragma once

#include <extdll.h>

#include <vector>

#include "../bot/bot_goal.h"
#include "../nav/pm_sim.h"
#include "weapon_spec.h"

enum GameFlags : unsigned int
{
	GAME_NONE       = 0,
	GAME_DEATHMATCH = 1 << 0,
	GAME_TEAMPLAY   = 1 << 1,
};

enum ItemKind
{
	ITEM_NONE = 0,
	ITEM_WEAPON,
	ITEM_AMMO,
	ITEM_PICKUP,
	ITEM_HEALTHCHARGER,
	ITEM_RECHARGE,
	ITEM_HEALVOLUME,
	ITEM_STATION,
};

inline bool ItemKindIsCharger(ItemKind kind)
{
	return kind == ITEM_HEALTHCHARGER || kind == ITEM_RECHARGE;
}

inline bool ItemKindIsVolume(ItemKind kind)
{
	return kind == ITEM_HEALVOLUME;
}

inline bool ItemKindIsBrush(ItemKind kind)
{
	return ItemKindIsCharger(kind) || ItemKindIsVolume(kind);
}

inline bool ItemKindUsesValue(ItemKind kind)
{
	return ItemKindIsCharger(kind) || ItemKindIsVolume(kind) || kind == ITEM_STATION;
}

enum DeployKind
{
	DEPLOY_TRIPMINE = 0,
	DEPLOY_SATCHEL,
	DEPLOY_COUNT,
};

enum AmbushKind
{
	AMBUSH_GRENADE = 0,
	AMBUSH_SNARK,
	AMBUSH_PENGUIN,
	AMBUSH_GRAPPLE,
	AMBUSH_FLASH,
	AMBUSH_SMOKE,
	AMBUSH_COUNT,
};

enum OffhandUse
{
	OFFHAND_NONE = 0,
	OFFHAND_ATTACK,
	OFFHAND_SCARED,
};

struct OffhandInfo
{
	OffhandUse use = OFFHAND_NONE;
	int type = 0;
	int count = 0;
	float pin = 0.f;
	float fuse = 0.f;
	float minRange = 0.f;
	float maxRange = 0.f;
	WeaponMode mode = {};
};

constexpr int kMaxOffhandSlots = 2;

struct AbilityInfo
{
	const char *name;
	const char *command;
	const char *desc;
	const char *args = nullptr;
};

struct RadioInfo
{
	const char *command;
	int code;
	const char *sound;
	const char *text;
};

constexpr int kRadioSignalBase = 100;

struct BotInventory;
struct CBot;

namespace Nav
{
struct NavMesh;
}

class IGameProfile
{
public:
	virtual ~IGameProfile() {}

	virtual const char *GetName() const = 0;
	virtual unsigned int GetFlags() const = 0;

	virtual bool IsDead(edict_t *pEdict) const = 0;

	virtual edict_t *MonsterEnemy(edict_t *ent) const = 0;

	virtual float EvaluateCombat(edict_t *pEdict, const BotInventory &inv) const = 0;

	virtual PmSim::FallRule FallDamage() const = 0;

	virtual void Respawn(edict_t *pEdict) const = 0;

	virtual bool PreThink(edict_t *) const { return false; }

	virtual bool OffhandRead(edict_t *, int, OffhandInfo &) const { return false; }

	virtual const char *OffhandCommand(int, bool) const { return nullptr; }

	virtual bool OffhandPrimed(edict_t *) const { return false; }

	virtual const char *HazardEntity() const { return nullptr; }

	virtual bool AbilityRun(CBot &, const Nav::NavMesh &) const { return false; }

	virtual int Abilities(const AbilityInfo *&list) const { list = nullptr; return 0; }

	virtual bool StartAbility(CBot &, const char *, const char *, edict_t *) const { return false; }

	virtual bool AbilityArg(const char *, const char *, char *, size_t) const { return false; }

	virtual bool CanProne(edict_t *) const { return false; }

	virtual int RadioCommands(const RadioInfo *&list) const { list = nullptr; return 0; }

	virtual bool BraceDucks() const { return false; }

	virtual void RefreshWorld() const {}

	virtual bool Disguised(edict_t *) const { return false; }

	virtual bool Cloaked(edict_t *) const { return false; }

	virtual bool HoldFire(const CBot &) const { return false; }

	virtual unsigned short FireToggle(const CBot &, bool) const { return 0; }

	virtual bool SpreadWide(edict_t *, int, void *, float, float &) const { return false; }

	virtual bool AirWide(edict_t *, int, void *, float) const { return false; }

	virtual bool BraceSpeed(edict_t *, int, void *, float, float &) const { return false; }

	virtual bool Penetrates(const CBot &, int, const Vector &, const Vector &, float) const { return false; }

	virtual bool Zoomed(edict_t *pEdict) const { return pEdict->v.fov != 0.f && pEdict->v.fov < 90.f; }

	virtual void AdjustView(CBot &, float, float &, float &) const {}

	virtual void MoveAdjust(CBot &, float &, float &, unsigned short &) const {}

	virtual unsigned short CreepButtons() const { return 0; }

	virtual float CreepSpeed() const { return 0.f; }

	virtual float MaxSpeed(edict_t *, float engineMax) const { return engineMax; }

	virtual bool CanDeploy(edict_t *) const { return false; }

	virtual float BlindSeconds(float fadeSec, float, float scale) const { return scale * fadeSec; }

	virtual bool ItemUsable(edict_t *, edict_t *) const { return true; }

	virtual float ItemWorth(edict_t *, edict_t *, float) const { return 0.f; }

	virtual float ItemRespawnIn(edict_t *, ItemKind kind) const { return ItemRespawnDelay(kind); }

	virtual bool Fortifies(edict_t *) const { return false; }

	virtual bool CanDetpack(edict_t *) const { return false; }

	virtual void NoteSound(edict_t *, const char *) const {}

	virtual void Patients(edict_t *, std::vector<edict_t *> &) const {}

	virtual ItemKind ClassifyItem(edict_t *ent) const = 0;

	virtual float ItemRespawnDelay(ItemKind kind) const = 0;

	virtual float ItemFullTimeout() const = 0;

	virtual float ItemUnreachableTimeout() const = 0;

	virtual float ChargerFullValue(ItemKind kind) const = 0;

	virtual float ChargerValue(ItemKind kind, edict_t *pEdict) const = 0;

	virtual const WeaponSpec *GetWeaponSpec(int id) const = 0;

	virtual int WeaponSlotCount() const = 0;

	virtual const WeaponSpec *WeaponSlot(int slot) const = 0;

	virtual int ItemSlots() const = 0;

	virtual bool ReadInventory(edict_t *player, BotInventory &out) const = 0;

	virtual bool SelectWeapon(edict_t *player, const WeaponSpec &spec) const = 0;

	virtual bool ModeAvailable(edict_t *player, const WeaponSpec &spec, const WeaponMode &mode) const = 0;

	virtual const char *AmmoEntity(int weaponId, WeaponAmmo pool) const = 0;

	virtual bool ItemPreferred(edict_t *ent, ItemKind kind) const = 0;

	virtual int MeleeWeapon() const = 0;

	virtual bool IsMeleeWeapon(int id) const = 0;

	virtual bool MeleeOnlyAllows(int id) const = 0;

	virtual int AmbushWeapon(AmbushKind kind) const = 0;

	virtual int DeployWeapon(DeployKind kind) const = 0;

	virtual const char *DeployEntity(DeployKind kind) const = 0;

	virtual bool ThrowLaunch(const WeaponMode &mode, float viewPitch, float &elevation,
		float &speed) const = 0;

	virtual bool IsFunTerminal(edict_t *ent) const = 0;

	virtual void ApplyAddArg(int iGame, edict_t *pEdict, const char *arg, char *out,
		unsigned int size) const = 0;
};

IGameProfile *GameProfile_Detect(const char *gamedir);

extern IGameProfile *g_pGameProfile;
