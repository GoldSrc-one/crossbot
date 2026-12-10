#include <extdll.h>
#include <meta_api.h>

#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <unordered_map>

#include "bot_traits.h"
#include "bot.h"
#include "bot_combat.h"
#include "bot_directive.h"
#include "bot_log.h"
#include "bot_manager.h"
#include "bot_move.h"
#include "bot_strategic.h"
#include "../brain/brain.h"
#include "../brain/brain_feed.h"
#include "../brain/json.h"
#include "../game/crossplay.h"
#include "../game/cvars.h"
#include "../game/game_profile.h"
#include "../game/objectives.h"
#include "../game/teams.h"
#include "../nav/nav.h"
#include "../nav/nav_query.h"

namespace BotTrait
{

namespace
{
	const char *const kNames[TRAIT_COUNT] = {
		"anxious", "fearless", "camper", "rusher", "walker", "loner", "sidekick", "marksman", "pointman",
		"nemesis", "slasher", "observant", "blind", "deaf", "sharpeyed", "sharpeared", "stubborn",
		"forgetful", "driven", "highping", "oblivious", "gamepad", "tourist", "bhopper", "croucher",
		"jumper", "shittalker", "supportive", "grenadier", "zigzagger", "headcrab", "headhunter", "grudge",
		"triggerhappy", "parkour", "radioman", "tagger", "lantern", "orbiter",
	};

	constexpr float kWalkShare = 0.52f;
	constexpr float kImpulseInterval = 1.f;
	constexpr float kCrowdHp = 60.f;
	constexpr float kCalloutNear = 1024.f;

	std::vector<std::string> g_names;
	std::unordered_map<std::string, Set> g_personas;

	std::string Lower(const char *s)
	{
		std::string out(s ? s : "");
		for (char &c : out)
			c = static_cast<char>(tolower(static_cast<unsigned char>(c)));
		return out;
	}

	int Find(const std::string &name)
	{
		for (int i = 0; i < TRAIT_COUNT; ++i)
		{
			if (name == kNames[i])
				return i;
		}
		return -1;
	}

	void Go(CBot &bot, const Vector &point, const char *why)
	{
		BotDirective::Step step;
		step.kind = BotDirective::STEP_GO;
		step.target.point = point;
		step.target.valid = true;
		BotDirective::Set(bot, &step, 1, 0.f);
		BOT_VLOG("CrossBot: %s %s to (%.0f,%.0f,%.0f)\n", bot.name, why, point.x, point.y, point.z);
	}

	void Follow(CBot &bot, edict_t *leader, const char *why)
	{
		BotDirective::Step step;
		step.kind = BotDirective::STEP_FOLLOW;
		step.target.ent.Set(leader);
		step.target.valid = true;
		BotDirective::Set(bot, &step, 1, 0.f);
		BOT_VLOG("CrossBot: %s %s %s\n", bot.name, why, CBotPlayerNameOf(leader));
	}

	bool Live(edict_t *ent)
	{
		return ent && CBotIsLivePlayer(ent) && !(g_pGameProfile && g_pGameProfile->IsDead(ent));
	}

	bool EnemySpawn(CBot &bot, const Nav::NavMesh &mesh, const std::vector<float> &costs, Vector &out)
	{
		int mine = Teams::TeamOf(bot.pEdict);
		float best = Nav::kUnreachableSeconds;
		bool team = Teams::Active(bot.pEdict);
		auto consider = [&](edict_t *ent, bool farthest) {
			const Nav::Area *area = Nav::FindAreaNearest(mesh, ent->v.origin);
			if (!area || area->id >= costs.size() || costs[area->id] >= Nav::kUnreachableSeconds)
				return;
			float cost = costs[area->id];
			if (best >= Nav::kUnreachableSeconds || (farthest ? cost > best : cost < best))
			{
				best = cost;
				out = ent->v.origin;
			}
		};

		if (team)
		{
			for (const Objectives::Spawn &spawn : Objectives::Get().spawns)
			{
				edict_t *ent = spawn.ent.Get();
				if (ent && spawn.team != 0 && spawn.team != mine)
					consider(ent, false);
			}
			if (best < Nav::kUnreachableSeconds)
				return true;
		}

		edict_t *ent = nullptr;
		while ((ent = FIND_ENTITY_BY_STRING(ent, "classname", "info_player_deathmatch")) != nullptr &&
			g_engfuncs.pfnIndexOfEdict(ent) != 0)
			consider(ent, true);
		return best < Nav::kUnreachableSeconds;
	}

	bool RandomArea(const Nav::NavMesh &mesh, const std::vector<float> &costs, Vector &out)
	{
		std::vector<uint32_t> reach;
		for (size_t i = 0; i < costs.size() && i < mesh.areas.size(); ++i)
		{
			if (costs[i] < Nav::kUnreachableSeconds)
				reach.push_back(static_cast<uint32_t>(i));
		}
		if (reach.empty())
			return false;
		out = mesh.areas[reach[g_engfuncs.pfnRandomLong(0, static_cast<int>(reach.size()) - 1)]].centroid;
		return true;
	}

	edict_t *SidekickLeader(const CBot &bot)
	{
		if (!Teams::Active(bot.pEdict))
		{
			edict_t *leader = bot.sidekickLeader.Get();
			return Live(leader) ? leader : nullptr;
		}

		edict_t *best = nullptr;
		float bestDist = 0.f;
		for (int i = 1; i <= gpGlobals->maxClients; ++i)
		{
			edict_t *ent = g_engfuncs.pfnPEntityOfEntIndex(i);
			if (!ent || ent == bot.pEdict || !Live(ent) || Teams::Of(bot.pEdict, ent) != Teams::REL_FRIEND)
				continue;
			float dist = (ent->v.origin - bot.pEdict->v.origin).Length();
			if (!best || dist < bestDist)
			{
				best = ent;
				bestDist = dist;
			}
		}
		return best;
	}
}

bool Enabled()
{
	cvar_t *cvar = CBotCvar("crossbot_traits");
	return !cvar || cvar->value != 0.f;
}

bool Has(const CBot &bot, Trait trait)
{
	return bot.traits.test(trait) && Enabled();
}

const char *Name(Trait trait)
{
	return trait >= 0 && trait < TRAIT_COUNT ? kNames[trait] : "?";
}

void Load()
{
	g_names.clear();
	g_personas.clear();

	char path[260];
	snprintf(path, sizeof(path), "%s/addons/crossbot/personas.json", XPlay::HyperDir());
	std::ifstream file(path, std::ios::binary);
	if (!file)
	{
		SERVER_PRINT("CrossBot: no addons/crossbot/personas.json; bots get generated names and no traits.\n");
		return;
	}

	std::stringstream text;
	text << file.rdbuf();
	Json::Doc doc;
	int root = -1;
	if (!doc.Parse(text.str()) || doc.TypeOf(root = doc.Root()) != Json::T_OBJECT)
	{
		SERVER_PRINT("CrossBot: personas.json is not a JSON object; ignored.\n");
		return;
	}

	char msg[256];
	for (int i = 0; i < doc.Count(root); ++i)
	{
		int key = doc.Key(root, i);
		std::string name = doc.Str(key);
		int list = key + 1;
		if (name.empty() || doc.TypeOf(list) != Json::T_ARRAY)
		{
			snprintf(msg, sizeof(msg), "CrossBot: personas.json entry '%s' is not a list of traits; skipped.\n",
				name.c_str());
			SERVER_PRINT(msg);
			continue;
		}

		Set traits;
		for (int t = 0; t < doc.Count(list); ++t)
		{
			std::string trait = doc.Str(doc.Element(list, t));
			int index = Find(Lower(trait.c_str()));
			if (index < 0)
			{
				snprintf(msg, sizeof(msg), "CrossBot: personas.json: '%s' has unknown trait '%s'.\n",
					name.c_str(), trait.c_str());
				SERVER_PRINT(msg);
				continue;
			}
			traits.set(index);
		}

		g_names.push_back(name);
		g_personas[Lower(name.c_str())] = traits;
	}
}

const std::vector<std::string> &Names()
{
	return g_names;
}

Set ForName(const char *name)
{
	auto it = g_personas.find(Lower(name));
	return it == g_personas.end() ? Set() : it->second;
}

void Describe(const Set &traits, char *out, size_t size)
{
	size_t used = 0;
	out[0] = '\0';
	for (int i = 0; i < TRAIT_COUNT && used < size; ++i)
	{
		if (!traits.test(i))
			continue;
		int n = snprintf(out + used, size - used, "%s%s", used ? " " : "", kNames[i]);
		if (n < 0)
			break;
		used += static_cast<size_t>(n);
	}
	if (!out[0])
		snprintf(out, size, "-");
}

void NoteDeath(CBot &bot)
{
	bot.deathPos = bot.pEdict->v.origin;
	bot.hasDeathPos = true;

	edict_t *killer = BotCombat::Attacker(bot.pEdict);
	if (!killer)
		return;
	if (Has(bot, SUPPORTIVE) && CBotIsLivePlayer(killer) && BrainFeed::IsHuman(killer))
	{
		std::string what = std::string("The human player ") + CBotPlayerNameOf(killer) + " just killed you.";
		Brain::Banter(bot, Brain::BANTER_DEATH, what.c_str());
	}
	if (Has(bot, GRUDGE) && CBotIsLivePlayer(killer))
	{
		bot.grudge.Set(killer);
		BOT_VLOG("CrossBot: %s holds a grudge against %s\n", bot.name, CBotPlayerNameOf(killer));
	}
	if (Has(bot, SIDEKICK) && CBotIsLivePlayer(killer))
		bot.sidekickLeader.Set(killer);
}

void OnRespawn(CBot &bot)
{
	bot.lifeRouted = false;
}

void Upkeep(CBot &bot)
{
	if (Has(bot, SIDEKICK))
	{
		edict_t *hit = BotCombat::DamageSource(bot.pEdict);
		if (hit && CBotIsLivePlayer(hit))
			bot.sidekickLeader.Set(hit);
	}

	edict_t *grudge = bot.grudge.Get();
	if (grudge && g_pGameProfile && g_pGameProfile->IsDead(grudge) && BotCombat::Attacker(grudge) == bot.pEdict)
	{
		BOT_VLOG("CrossBot: %s settled its grudge with %s\n", bot.name, CBotPlayerNameOf(grudge));
		bot.grudge.Clear();
	}

	if (Has(bot, SHITTALKER))
	{
		for (int i = 1; i <= gpGlobals->maxClients && i < static_cast<int>(ARRAYSIZE(bot.humanAlive)); ++i)
		{
			edict_t *ent = g_engfuncs.pfnPEntityOfEntIndex(i);
			bool alive = Live(ent);
			bool was = bot.humanAlive[i];
			bot.humanAlive[i] = alive;
			if (!was || alive || !CBotIsLivePlayer(ent) || !BrainFeed::IsHuman(ent))
				continue;
			if (BotCombat::Attacker(ent) != bot.pEdict)
				continue;
			std::string what = std::string("You just killed the human player ") + CBotPlayerNameOf(ent) + ".";
			Brain::Banter(bot, Brain::BANTER_KILL, what.c_str());
		}
	}

	if (Has(bot, RADIOMAN))
	{
		edict_t *target = bot.sense.target.Get();
		edict_t *hit = BotCombat::DamageSource(bot.pEdict);
		if (target && target != bot.calloutTarget)
		{
			bot.calloutTarget = target;
			Callout(bot, (std::string("You spotted the enemy ") + CBotTargetNameOf(target) + ".").c_str());
		}
		else if (hit)
			Callout(bot, (std::string("You are taking fire from ") + CBotTargetNameOf(hit) + ".").c_str());
	}
}

void Callout(CBot &bot, const char *what)
{
	if (Has(bot, RADIOMAN))
		Brain::Banter(bot, Brain::BANTER_CALLOUT, what);
}

void NoteFriendDeath(CBot &bot, const CBot &dead)
{
	if (!Has(bot, RADIOMAN) || (dead.pEdict->v.origin - bot.pEdict->v.origin).Length() > kCalloutNear)
		return;
	Callout(bot, (std::string("Your teammate ") + dead.name + " just died near you.").c_str());
}

void ApplyMove(CBot &bot, float &fmove, float &smove, unsigned short &buttons, unsigned char &impulse)
{
	if (bot.traits.none() || !Enabled())
		return;

	edict_t *pEdict = bot.pEdict;

	if (bot.combat.active)
	{
		if (bot.traits.test(CROUCHER))
			buttons |= IN_DUCK;
		if (bot.traits.test(JUMPER) && (pEdict->v.flags & FL_ONGROUND) != 0 && !BotFire::Footing(bot, buttons))
			buttons |= IN_JUMP;
	}

	bool launch = bot.waypointIndex < bot.waypoints.size() && bot.waypoints[bot.waypointIndex].airmoveLaunch;
	if (bot.traits.test(WALKER) && (buttons & IN_JUMP) == 0 && !bot.airmoveActive && !bot.bunnyAirborne &&
		!launch && !bot.crabTarget.Get())
	{
		float walk = kWalkShare * Bot_MaxSpeed(pEdict);
		float drive = sqrtf(fmove * fmove + smove * smove);
		if (walk > 0.f && drive > walk)
		{
			fmove *= walk / drive;
			smove *= walk / drive;
		}
	}

	float now = gpGlobals->time;
	if (now < bot.traitImpulseTime && bot.traitImpulseTime - now <= kImpulseInterval)
		return;
	if (bot.traits.test(TAGGER))
	{
		impulse = 201;
		bot.traitImpulseTime = now + kImpulseInterval;
	}
	else if (bot.traits.test(LANTERN))
	{
		if ((pEdict->v.effects & (EF_DIMLIGHT | EF_BRIGHTLIGHT)) == 0)
			impulse = 100;
		bot.traitImpulseTime = now + kImpulseInterval;
	}
}

const Nav::HurtLog *PlanHurt(const CBot &bot)
{
	if (Has(bot, FORGETFUL))
		return nullptr;
	const Nav::NavMesh *mesh = Nav::Get();
	if (!Has(bot, LONER) || !mesh)
		return &bot.hurt;

	static Nav::HurtLog scratch;
	scratch = bot.hurt;
	float now = gpGlobals->time;
	for (int i = 1; i <= gpGlobals->maxClients; ++i)
	{
		edict_t *ent = g_engfuncs.pfnPEntityOfEntIndex(i);
		if (!ent || ent == bot.pEdict || !CBotIsLivePlayer(ent))
			continue;
		const Nav::Area *area = Nav::FindAreaNearest(*mesh, ent->v.origin);
		if (area)
			scratch.Add(area->id, true, kCrowdHp, now);
	}
	return &scratch;
}

void Route(CBot &bot, const Nav::NavMesh &mesh)
{
	if (bot.traits.none() || !Enabled() || bot.currentAreaId < 0)
		return;

	bool first = !bot.lifeRouted;
	bot.lifeRouted = true;

	if (bot.traits.test(SIDEKICK))
	{
		edict_t *leader = SidekickLeader(bot);
		if (leader && !BotStrategic::AnyUrgent(bot))
			Follow(bot, leader, "tags along with");
		return;
	}

	bool rusher = first && bot.traits.test(RUSHER);
	bool stubborn = first && bot.traits.test(STUBBORN) && bot.hasDeathPos;
	bool tourist = bot.traits.test(TOURIST) && (first || g_engfuncs.pfnRandomFloat(0.f, 3.f) < 2.f);
	if (!rusher && !stubborn && !tourist)
		return;
	if (BotStrategic::AnyUrgent(bot))
		return;

	std::vector<float> costs;
	Nav::AreaCosts(mesh, static_cast<uint32_t>(bot.currentAreaId), costs, Bot_GravityMultiplier(bot.pEdict), 0.f,
		Bot_MaxSpeed(bot.pEdict), NavPlan::RangeBias(), Bot_FallDamage(bot));

	Vector point;
	if (rusher && EnemySpawn(bot, mesh, costs, point))
		Go(bot, point, "rushes the enemy spawn");
	else if (stubborn)
		Go(bot, bot.deathPos, "goes back to where it died");
	else if (tourist && RandomArea(mesh, costs, point))
		Go(bot, point, "wanders off");
}

void PrintStatus()
{
	char msg[512];
	snprintf(msg, sizeof(msg), "CrossBot: traits %s, %d personas loaded\n", Enabled() ? "on" : "off",
		static_cast<int>(g_names.size()));
	SERVER_PRINT(msg);

	for (int i = 0; i < BotManager::Slots(); ++i)
	{
		const CBot *bot = BotManager::Slot(i);
		if (!bot)
			continue;
		char list[384];
		Describe(bot->traits, list, sizeof(list));
		snprintf(msg, sizeof(msg), "  %-24s %s\n", bot->name, list);
		SERVER_PRINT(msg);
	}
}

}
