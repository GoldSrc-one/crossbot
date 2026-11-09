#include <extdll.h>
#include <meta_api.h>
#include <commonmacros.h>

#include <stdio.h>
#include <string.h>

#include "../../bot/bot_move.h"
#include "../../bot/bot_timing.h"
#include "../crossplay.h"
#include "../ent_handle.h"
#include "../fake_cmd.h"
#include "../gamedata.h"
#include "firearms_profile.h"

namespace
{
	constexpr int kMaxPlayers = 32;
	constexpr float kJoinInterval = 1.2f;
	constexpr int kTeamAuto = 5;

	enum
	{
		MENU_CUSTOM_ARMOR = 1,
		MENU_PICK_SKILL_DONE = 12,
		MENU_CONFIGURATIONS = 14,
		MENU_CHOOSE_TEAM = 19,
		MENU_PICK_SKILL = 20,
	};

	const char *const kTeams[] = { "red", "blue" };

	int g_team[kMaxPlayers + 1];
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

	void Run(edict_t *pEdict, const char *fmt, int value)
	{
		char cmd[48];
		snprintf(cmd, sizeof(cmd), fmt, value);
		FakeCmd::Run(pEdict, cmd);
	}
}

void CFirearmsProfile::ApplyAddArg(int, edict_t *pEdict, const char *arg, char *out, unsigned int size) const
{
	int team = 0;
	for (int i = 0; i < 2 && arg && arg[0]; ++i)
	{
		if (CB_STRICMP(arg, kTeams[i]) == 0)
			team = i + 1;
	}
	if (arg && arg[0] && strcmp(arg, "*") != 0 && !team)
		SERVER_PRINT("CrossBot: Firearms team is red or blue -- auto-assigning.\n");

	int slot = PlayerSlot(pEdict);
	if (slot)
	{
		g_team[slot] = team;
		g_nextJoin[slot] = 0.f;
	}

	if (out && size)
		snprintf(out, size, "%s", team ? kTeams[team - 1] : "auto");
}

bool CFirearmsProfile::PreThink(edict_t *pEdict) const
{
	void *priv = CBotPrivateData(pEdict);
	int slot = PlayerSlot(pEdict);
	if (!priv || !slot || g_offsets->plr_iMenu < 0)
		return CHLDMProfile::PreThink(pEdict);

	int menu = GameData::Peek<int>(priv, g_offsets->plr_iMenu);
	if (menu != MENU_CHOOSE_TEAM && menu != MENU_CONFIGURATIONS && menu != MENU_CUSTOM_ARMOR &&
		menu != MENU_PICK_SKILL && menu != MENU_PICK_SKILL_DONE)
		return CHLDMProfile::PreThink(pEdict);

	float now = gpGlobals->time;
	if (now >= g_nextJoin[slot] || g_nextJoin[slot] - now > kJoinInterval)
	{
		g_nextJoin[slot] = now + kJoinInterval;
		switch (menu)
		{
		case MENU_CHOOSE_TEAM:
			Run(pEdict, "jointeam %d", g_team[slot] ? g_team[slot] : kTeamAuto);
			break;
		case MENU_CONFIGURATIONS:
			Run(pEdict, "vguimenuoption %d", 1);
			break;
		case MENU_CUSTOM_ARMOR:
			FakeCmd::Run(pEdict, "usingpreconfig");
			Run(pEdict, "loadpreconfig 7 %d", RANDOM_LONG(2, 9));
			Run(pEdict, "loadpreconfig 4 %d", RANDOM_LONG(2, 6));
			FakeCmd::Run(pEdict, "finishedpreconfig");
			break;
		case MENU_PICK_SKILL:
			Run(pEdict, "setskill %d", 1);
			break;
		default:
			Run(pEdict, "vguimenuoption %d", 1);
			break;
		}
	}

	IdleMove(pEdict);
	return true;
}
