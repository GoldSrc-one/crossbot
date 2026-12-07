#include <extdll.h>
#include <meta_api.h>

#include <cstdio>

#include "bot_difficulty.h"
#include "bot.h"
#include "bot_traits.h"
#include "../game/cvars.h"

namespace BotDiff
{

namespace
{
	const Row kTable[DIFF_COUNT] = {
		{ "easy",   0.40f, 0.85f, 0.25f, 0.50f, 0.000f, 10,  0, true,  true,  true,  false, false, false, false, false, false, false, 2.00f, -0.15f, 0.25f, 1.50f, 1.50f, 0.25f },
		{ "normal", 0.30f, 1.00f, 0.15f, 0.25f, 2.000f, 40,  0, true,  true,  true,  false, false, false, false, false, false, false, 1.50f, -0.05f, 0.15f, 1.00f, 1.00f, 0.20f },
		{ "hard",   0.25f, 1.10f, 0.10f, 0.25f, 1.500f, 60, 70, true,  true,  true,  false, false, false, true,  true,  false, false, 1.25f,  0.00f, 0.10f, 0.75f, 0.80f, 0.15f },
		{ "expert", 0.20f, 1.20f, 0.05f, 0.25f, 1.125f, 90, 90, false, false, false, true,  true,  true,  true,  true,  true,  true,  1.00f,  0.00f, 0.05f, 0.50f, 0.75f, 0.10f },
	};

	bool Boolean(const char *name, bool tiered)
	{
		float pin = Pin(name);
		return pin >= 0.f ? pin != 0.f : tiered;
	}

	float Scalar(const char *name, float tiered)
	{
		float pin = Pin(name);
		return pin >= 0.f ? pin : tiered;
	}
}

Tier Current()
{
	cvar_t *cvar = CBotCvar("crossbot_difficulty");
	if (!cvar)
		return DIFF_NORMAL;

	int level = static_cast<int>(cvar->value);
	if (level < DIFF_EASY)
		return DIFF_EASY;
	if (level > DIFF_EXPERT)
		return DIFF_EXPERT;

	return static_cast<Tier>(level);
}

const Row &Table(Tier tier)
{
	if (tier < DIFF_EASY || tier > DIFF_EXPERT)
		tier = DIFF_NORMAL;

	return kTable[tier];
}

const char *Name(Tier tier)
{
	return Table(tier).name;
}

float Pin(const char *name)
{
	cvar_t *cvar = CBotCvar(name);
	return (cvar && cvar->value >= 0.f) ? cvar->value : -1.f;
}

void AimDelay(float &loOut, float &hiOut)
{
	float pin = Pin("crossbot_aim_delay");
	if (pin >= 0.f)
	{
		loOut = pin;
		hiOut = pin;
		return;
	}

	float mid = Table(Current()).aimDelay;
	loOut = mid * (1.f - kDelaySpread);
	hiOut = mid * (1.f + kDelaySpread);
}

float TurnScale()
{
	return Scalar("crossbot_turn_scale", Table(Current()).turnScale);
}

float AimGain()
{
	return Scalar("crossbot_aim_gain", Table(Current()).aimGain);
}

float OppoInterval()
{
	return Scalar("crossbot_oppo_interval", Table(Current()).oppoInterval);
}

bool BackCheck(float &loOut, float &hiOut)
{
	float mid = Scalar("crossbot_back_check", Table(Current()).backPeriod);
	if (mid <= 0.f)
		return false;

	loOut = mid * (1.f - kBackSpread);
	hiOut = mid * (1.f + kBackSpread);
	return true;
}

int HeadPct()
{
	return static_cast<int>(Scalar("crossbot_head_pct",
		static_cast<float>(Table(Current()).headPct)));
}

int PredictPct()
{
	return static_cast<int>(Scalar("crossbot_predict_pct",
		static_cast<float>(Table(Current()).predictPct)));
}

bool CombatInterrupt()
{
	return Boolean("crossbot_combat_interrupt", Table(Current()).combatInterrupt);
}

bool Camp()
{
	return Boolean("crossbot_camp", Table(Current()).camp);
}

bool AmbushOverride()
{
	return Boolean("crossbot_ambush", Table(Current()).ambushOverride);
}

bool PickupPriority()
{
	return Boolean("crossbot_pickup_priority", Table(Current()).pickupPriority);
}

bool GaussPolicy()
{
	return Boolean("crossbot_gauss", Table(Current()).gaussPolicy);
}

bool BunnyHop()
{
	return Boolean("crossbot_bunnyhop", Table(Current()).bunnyHop);
}

bool GrenadeCook()
{
	return Boolean("crossbot_grenade_cook", Table(Current()).grenadeCook);
}

bool Backstab()
{
	return Boolean("crossbot_backstab", Table(Current()).backstab);
}

bool BraceMoving()
{
	return Boolean("crossbot_brace_moving", Table(Current()).braceMoving);
}

bool Wallbang()
{
	return Boolean("crossbot_wallbang", Table(Current()).wallbang);
}

float SpreadFit()
{
	return Scalar("crossbot_spread_fit", Table(Current()).spreadFit);
}

void SpreadWait(float &loOut, float &hiOut)
{
	const Row &row = Table(Current());
	loOut = row.spreadEarly;
	hiOut = row.spreadLate;
}

float NoticeScale()
{
	return Scalar("crossbot_notice", Table(Current()).noticeScale);
}

void AimRing(float &startOut, float &minOut)
{
	const Row &row = Table(Current());
	startOut = Scalar("crossbot_aim_ring", row.ringStart);
	minOut = row.ringMin < startOut ? row.ringMin : startOut;
}

namespace
{
	bool Pinned(const char *name)
	{
		return Pin(name) >= 0.f;
	}
}

void AimDelay(const CBot &bot, float &loOut, float &hiOut)
{
	AimDelay(loOut, hiOut);
	if (Pinned("crossbot_aim_delay") || !BotTrait::Has(bot, BotTrait::HIGHPING))
		return;
	loOut *= 2.f;
	hiOut *= 2.f;
}

float TurnScale(const CBot &bot)
{
	float turn = TurnScale();
	return !Pinned("crossbot_turn_scale") && BotTrait::Has(bot, BotTrait::GAMEPAD) ? turn * 0.5f : turn;
}

float OppoInterval(const CBot &bot)
{
	float interval = OppoInterval();
	return !Pinned("crossbot_oppo_interval") && BotTrait::Has(bot, BotTrait::PARKOUR) ? interval * 0.25f : interval;
}

bool BackCheck(const CBot &bot, float &loOut, float &hiOut)
{
	if (Pinned("crossbot_back_check") || !BotTrait::Has(bot, BotTrait::OBSERVANT))
		return BackCheck(loOut, hiOut);

	float mid = Table(Current()).backPeriod;
	if (mid <= 0.f)
		mid = Table(DIFF_NORMAL).backPeriod;
	mid *= 0.5f;
	loOut = mid * (1.f - kBackSpread);
	hiOut = mid * (1.f + kBackSpread);
	return true;
}

int HeadPct(const CBot &bot)
{
	return !Pinned("crossbot_head_pct") && BotTrait::Has(bot, BotTrait::HEADHUNTER) ? 100 : HeadPct();
}

int PredictPct(const CBot &bot)
{
	int pct = PredictPct();
	return !Pinned("crossbot_predict_pct") && BotTrait::Has(bot, BotTrait::TRIGGERHAPPY) && pct < 90 ? 90 : pct;
}

bool CombatInterrupt(const CBot &bot)
{
	return !Pinned("crossbot_combat_interrupt") && BotTrait::Has(bot, BotTrait::DRIVEN) ? false : CombatInterrupt();
}

bool Camp(const CBot &bot)
{
	return !Pinned("crossbot_camp") && BotTrait::Has(bot, BotTrait::CAMPER) ? true : Camp();
}

bool BunnyHop(const CBot &bot)
{
	return !Pinned("crossbot_bunnyhop") && BotTrait::Has(bot, BotTrait::BHOPPER) ? true : BunnyHop();
}

bool Wallbang(const CBot &bot)
{
	return !Pinned("crossbot_wallbang") && BotTrait::Has(bot, BotTrait::SHARPEARED) ? true : Wallbang();
}

float NoticeScale(const CBot &bot)
{
	float scale = NoticeScale();
	if (Pinned("crossbot_notice"))
		return scale;
	if (BotTrait::Has(bot, BotTrait::OBLIVIOUS))
		scale *= 2.f;
	if (BotTrait::Has(bot, BotTrait::BLIND))
		scale *= 3.f;
	if (BotTrait::Has(bot, BotTrait::SHARPEYED))
		scale /= 1.5f;
	return scale;
}

void AimRing(const CBot &bot, float &startOut, float &minOut)
{
	AimRing(startOut, minOut);
	if (!Pinned("crossbot_aim_ring") && BotTrait::Has(bot, BotTrait::ORBITER))
		startOut *= 3.f;
}

void PrintStatus()
{
	Tier tier = Current();
	char msg[256];
	float lo = 0.f, hi = 0.f;

	snprintf(msg, sizeof(msg), "CrossBot: difficulty %d (%s)\n", static_cast<int>(tier), Name(tier));
	SERVER_PRINT(msg);

	AimDelay(lo, hi);
	snprintf(msg, sizeof(msg), "  %-18s %.3f-%.3f  %s\n", "aim_delay", lo, hi,
		Pin("crossbot_aim_delay") >= 0.f ? "pinned" : "tier");
	SERVER_PRINT(msg);

	snprintf(msg, sizeof(msg), "  %-18s %-12.2f %s\n", "turn_scale", TurnScale(),
		Pin("crossbot_turn_scale") >= 0.f ? "pinned" : "tier");
	SERVER_PRINT(msg);

	snprintf(msg, sizeof(msg), "  %-18s %-12.2f %s\n", "aim_gain", AimGain(),
		Pin("crossbot_aim_gain") >= 0.f ? "pinned" : "tier");
	SERVER_PRINT(msg);

	AimRing(lo, hi);
	snprintf(msg, sizeof(msg), "  %-18s %.2f->%.2f    %s\n", "aim_ring", lo, hi,
		Pin("crossbot_aim_ring") >= 0.f ? "pinned" : "tier");
	SERVER_PRINT(msg);

	snprintf(msg, sizeof(msg), "  %-18s %-12.2f %s\n", "oppo_interval", OppoInterval(),
		Pin("crossbot_oppo_interval") >= 0.f ? "pinned" : "tier");
	SERVER_PRINT(msg);

	if (BackCheck(lo, hi))
		snprintf(msg, sizeof(msg), "  %-18s %.3f-%.3f  %s\n", "back_check", lo, hi,
			Pin("crossbot_back_check") >= 0.f ? "pinned" : "tier");
	else
		snprintf(msg, sizeof(msg), "  %-18s %-12s %s\n", "back_check", "off",
			Pin("crossbot_back_check") >= 0.f ? "pinned" : "tier");
	SERVER_PRINT(msg);

	snprintf(msg, sizeof(msg), "  %-18s %-12d %s\n", "head_pct", HeadPct(),
		Pin("crossbot_head_pct") >= 0.f ? "pinned" : "tier");
	SERVER_PRINT(msg);

	snprintf(msg, sizeof(msg), "  %-18s %-12d %s\n", "predict_pct", PredictPct(),
		Pin("crossbot_predict_pct") >= 0.f ? "pinned" : "tier");
	SERVER_PRINT(msg);

	SpreadWait(lo, hi);
	snprintf(msg, sizeof(msg), "  %-18s %-12.2f %s\n", "spread_fit", SpreadFit(),
		Pin("crossbot_spread_fit") >= 0.f ? "pinned" : "tier");
	SERVER_PRINT(msg);
	snprintf(msg, sizeof(msg), "  %-18s %+.3f..%+.3f  tier\n", "spread_wait", lo, hi);
	SERVER_PRINT(msg);

	snprintf(msg, sizeof(msg), "  %-18s %-12.2f %s\n", "notice", NoticeScale(),
		Pin("crossbot_notice") >= 0.f ? "pinned" : "tier");
	SERVER_PRINT(msg);

	static const char *kFlagNames[] = {
		"combat_interrupt", "camp", "ambush_override", "pickup_priority", "gauss", "bunnyhop",
		"grenade_cook", "backstab", "brace_moving", "wallbang" };
	static const char *kFlagCvars[] = {
		"crossbot_combat_interrupt", "crossbot_camp", "crossbot_ambush",
		"crossbot_pickup_priority", "crossbot_gauss", "crossbot_bunnyhop",
		"crossbot_grenade_cook", "crossbot_backstab", "crossbot_brace_moving", "crossbot_wallbang" };
	const bool flags[] = { CombatInterrupt(), Camp(), AmbushOverride(),
		PickupPriority(), GaussPolicy(), BunnyHop(), GrenadeCook(), Backstab(), BraceMoving(), Wallbang() };

	for (int i = 0; i < static_cast<int>(ARRAYSIZE(flags)); ++i)
	{
		snprintf(msg, sizeof(msg), "  %-18s %-12s %s\n", kFlagNames[i], flags[i] ? "on" : "off",
			Pin(kFlagCvars[i]) >= 0.f ? "pinned" : "tier");
		SERVER_PRINT(msg);
	}
}

}
