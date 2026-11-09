#include <extdll.h>
#include <meta_api.h>
#include <commonmacros.h>

#include <stdio.h>
#include <string.h>

#include "../../bot/bot_move.h"
#include "../../bot/bot_timing.h"
#include "../crossplay.h"
#include "../fake_cmd.h"
#include "pvk_profile.h"

namespace
{
	constexpr int kMaxPlayers = 32;
	constexpr float kJoinInterval = 1.2f;
	constexpr int kSuitBit = 1 << 31;

	const char *const kTeams[] = { "pirates", "vikings", "knights" };

	int g_team[kMaxPlayers + 1];
	int g_step[kMaxPlayers + 1];
	bool g_joined[kMaxPlayers + 1];
	float g_nextJoin[kMaxPlayers + 1];

	int PlayerSlot(edict_t *pEdict)
	{
		int index = g_engfuncs.pfnIndexOfEdict(pEdict);
		return (index >= 1 && index <= kMaxPlayers) ? index : 0;
	}

	void IdleMove(edict_t *pEdict)
	{
		byte msec = Bot_FrameMsec();
		BotTiming::BeginMove(pEdict, msec);
		g_engfuncs.pfnRunPlayerMove(pEdict, pEdict->v.v_angle, 0.f, 0.f, 0.f, 0, 0, msec);
		BotTiming::EndMove(pEdict);
	}
}

void CPvKProfile::ApplyAddArg(int, edict_t *pEdict, const char *arg, char *out, unsigned int size) const
{
	int team = 0;
	for (int i = 0; i < 3 && arg && arg[0]; ++i)
	{
		if (CB_STRNICMP(arg, kTeams[i], 1) == 0)
			team = i + 1;
	}
	if (arg && arg[0] && strcmp(arg, "*") != 0 && !team)
		SERVER_PRINT("CrossBot: PvK team is pirates, vikings or knights -- picking one at random.\n");

	int slot = PlayerSlot(pEdict);
	if (slot)
	{
		g_team[slot] = team;
		g_step[slot] = 0;
		g_joined[slot] = false;
		g_nextJoin[slot] = 0.f;
	}

	if (out && size)
		snprintf(out, size, "%s", team ? kTeams[team - 1] : "random");
}

bool CPvKProfile::PreThink(edict_t *pEdict) const
{
	int slot = PlayerSlot(pEdict);
	if (!slot || g_joined[slot])
		return CHLDMProfile::PreThink(pEdict);

	if (pEdict->v.iuser1 == 0 && pEdict->v.deadflag == DEAD_NO && (pEdict->v.weapons & ~kSuitBit) != 0)
	{
		g_joined[slot] = true;
		return CHLDMProfile::PreThink(pEdict);
	}

	float now = gpGlobals->time;
	if (now >= g_nextJoin[slot] || g_nextJoin[slot] - now > kJoinInterval)
	{
		g_nextJoin[slot] = now + kJoinInterval;

		char cmd[32];
		if (g_step[slot] == 0)
			snprintf(cmd, sizeof(cmd), "jointeam %d", g_team[slot] ? g_team[slot] : static_cast<int>(RANDOM_LONG(1, 3)));
		else if (g_step[slot] == 1)
			snprintf(cmd, sizeof(cmd), "classchange");
		else
			snprintf(cmd, sizeof(cmd), "menuselect %d", static_cast<int>(RANDOM_LONG(1, 3)));
		g_step[slot] = (g_step[slot] + 1) % 3;
		FakeCmd::Run(pEdict, cmd);
	}

	IdleMove(pEdict);
	return true;
}
