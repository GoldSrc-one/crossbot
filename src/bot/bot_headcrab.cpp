#include <extdll.h>
#include <meta_api.h>

#include <algorithm>
#include <cmath>

#include "bot_headcrab.h"
#include "bot.h"
#include "bot_aim.h"
#include "bot_camp.h"
#include "bot_log.h"
#include "bot_move.h"
#include "bot_move_nav.h"
#include "bot_sense.h"
#include "bot_traits.h"
#include "../game/game_profile.h"
#include "../nav/nav_math.h"

namespace
{
	constexpr float kScanInterval = 0.5f;
	constexpr float kScanRadius = 768.f;
	constexpr float kJumpRange = 96.f;
	constexpr float kContact = 32.f;
	constexpr float kRideGrace = 1.f;
	constexpr float kRideCorrect = 4.f;
	constexpr float kStandHalf = 36.f;
	constexpr float kDuckHalf = 18.f;
	constexpr float kHeadSlack = 2.f;
	constexpr float kProgressStep = 8.f;
	constexpr float kGiveUp = 4.f;
	constexpr float kRetry = 5.f;
	constexpr float kArcSeconds = 1.f;
	constexpr int kHullDuck = 3;

	bool Live(edict_t *ent)
	{
		return ent && CBotIsLivePlayer(ent) && !(g_pGameProfile && g_pGameProfile->IsDead(ent));
	}

	bool Crouched(const edict_t *ent)
	{
		return (ent->v.flags & FL_DUCKING) != 0;
	}

	float Dist2D(const Vector &a, const Vector &b)
	{
		return Vector(a.x - b.x, a.y - b.y, 0.f).Length();
	}

	bool RoomAbove(edict_t *ent)
	{
		Vector spot(ent->v.origin.x, ent->v.origin.y, ent->v.absmax.z + kStandHalf + 1.f);
		TraceResult tr;
		TRACE_HULL(spot, spot, ignore_monsters, human_hull, ent, &tr);
		return !tr.fStartSolid && !tr.fAllSolid;
	}

	edict_t *Pick(const CBot &bot)
	{
		edict_t *best = nullptr;
		float bestDist = kScanRadius;
		for (int i = 1; i <= gpGlobals->maxClients; ++i)
		{
			edict_t *ent = g_engfuncs.pfnPEntityOfEntIndex(i);
			if (!ent || ent == bot.pEdict || !Live(ent) || !Crouched(ent))
				continue;
			float dist = (ent->v.origin - bot.pEdict->v.origin).Length();
			if (dist >= bestDist || !RoomAbove(ent))
				continue;
			best = ent;
			bestDist = dist;
		}
		return best;
	}

	bool ArcOverHead(CBot &bot, edict_t *target, float yaw)
	{
		edict_t *me = bot.pEdict;
		float speed = Vector(me->v.velocity.x, me->v.velocity.y, 0.f).Length();
		Bot_SimulateAirmoveArc(me, me->v.origin, nullptr, yaw, speed, true, kHullDuck, 0.f, kArcSeconds,
			bot.probeArc);
		for (const Vector &p : bot.probeArc.points)
		{
			if (Dist2D(p, target->v.origin) > kContact)
				continue;
			return p.z - kDuckHalf >= target->v.absmax.z - kHeadSlack;
		}
		return false;
	}

	void Drop(CBot &bot, const char *why, float retry)
	{
		edict_t *target = bot.crabTarget.Get();
		BOT_VLOG("CrossBot: %s lets go of %s (%s)\n", bot.name, target ? CBotPlayerNameOf(target) : "?", why);
		bot.crabTarget.Clear();
		bot.crabNextScan = gpGlobals->time + retry;
	}
}

namespace BotHeadcrab
{

bool Run(CBot &bot)
{
	if (!BotTrait::Has(bot, BotTrait::HEADCRAB))
		return false;

	edict_t *me = bot.pEdict;
	float now = gpGlobals->time;
	edict_t *target = bot.crabTarget.Get();
	if (target && !Live(target))
	{
		Drop(bot, "it died", kScanInterval);
		target = nullptr;
	}

	bool onTop = target && me->v.groundentity == target;
	if (onTop)
	{
		if (now - bot.crabOnTop >= kRideGrace)
			BOT_VLOG("CrossBot: %s lands on %s\n", bot.name, CBotPlayerNameOf(target));
		bot.crabOnTop = now;
	}
	bool riding = target && (onTop || (now - bot.crabOnTop < kRideGrace &&
		Dist2D(me->v.origin, target->v.origin) < kContact && me->v.absmin.z >= target->v.absmax.z - kHeadSlack));

	if (!riding)
	{
		if (target && !Crouched(target))
			Drop(bot, "it stood up", kScanInterval);
		else if (target && (target->v.origin - me->v.origin).Length() > kScanRadius)
			Drop(bot, "it got away", kScanInterval);
		else if (target && now - bot.crabProgressTime > kGiveUp)
			Drop(bot, "no way up", kRetry);
		target = bot.crabTarget.Get();

		if (!target && now >= bot.crabNextScan && !bot.camp.directed)
		{
			bot.crabNextScan = now + kScanInterval;
			target = Pick(bot);
			if (target)
			{
				BotCamp::Leave(bot, "headcrab");
				bot.crabTarget.Set(target);
				bot.crabProgressTime = now;
				bot.crabBestDist = kScanRadius * 2.f;
				BOT_VLOG("CrossBot: %s goes for the head of %s\n", bot.name, CBotPlayerNameOf(target));
			}
		}
		if (!target)
			return false;
	}

	Vector head(target->v.origin.x, target->v.origin.y, target->v.absmax.z);
	Vector eye = me->v.origin + me->v.view_ofs;
	float yaw = 0.f, pitch = 0.f;
	if (BotAim::LosAngles(eye, head, yaw, pitch))
		bot.desiredAngles = Vector(pitch, yaw, 0.f);
	BotSense::ApplyLook(bot);
	Vector angles = Bot_UpdateFacing(bot);

	Vector to(target->v.origin.x - me->v.origin.x, target->v.origin.y - me->v.origin.y, 0.f);
	float dist = to.Length();
	float maxSpeed = Bot_MaxSpeed(me);
	Vector wish;
	unsigned short buttons = 0;

	if (riding)
	{
		wish = Vector(target->v.velocity.x, target->v.velocity.y, 0.f) + to * kRideCorrect;
		if (!bot.combat.active && onTop && (me->v.flags & FL_ONGROUND) != 0)
			buttons |= IN_DUCK | IN_JUMP;
	}
	else
	{
		if (dist < bot.crabBestDist - kProgressStep)
		{
			bot.crabBestDist = dist;
			bot.crabProgressTime = now;
		}
		wish = dist > 0.001f ? to * (maxSpeed / dist) : Vector(0.f, 0.f, 0.f);
		float toYaw = atan2f(to.y, to.x) * (180.f / NavMath::kPiF);
		if ((me->v.flags & FL_ONGROUND) == 0)
			buttons |= IN_DUCK;
		else if (dist <= kJumpRange && ArcOverHead(bot, target, toYaw))
			buttons |= IN_JUMP | IN_DUCK;
	}

	float fmove = 0.f, smove = 0.f;
	float len = wish.Length();
	if (len > 0.001f)
		Bot_DecomposeMove(angles.y, wish * (1.f / len), std::min(len, maxSpeed), fmove, smove);
	bot.moveForward = fmove;
	bot.moveSide = smove;
	bot.lastProgressTime = now;
	Bot_RunPlayerMove(bot, angles, fmove, smove, buttons);
	return true;
}

}
