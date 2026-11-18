#include <extdll.h>
#include <meta_api.h>

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../game/ent_handle.h"
#include "bot_smoke.h"

namespace
{
	constexpr int kMaxClouds = 16;
	constexpr float kRadius = 200.f;
	constexpr float kOpaque = 330.f;
	constexpr float kLinger = 4.f;

	struct Cloud
	{
		CBotEntHandle grenade;
		Vector centre;
		float born = 0.f;
		float gone = 0.f;
		bool used = false;
	};

	Cloud g_clouds[kMaxClouds];

	float Density(Cloud &c)
	{
		if (!c.used)
			return 0.f;
		float now = gpGlobals->time;
		if (c.grenade.Get())
		{
			c.gone = 0.f;
			return 1.f;
		}
		if (c.gone <= 0.f)
			c.gone = now;
		float left = kLinger - (now - c.gone);
		if (left <= 0.f)
		{
			c.used = false;
			return 0.f;
		}
		return left / kLinger;
	}

	float Smoked(const Cloud &c, const Vector &from, const Vector &dir, float len)
	{
		Vector rel = c.centre - from;
		float along = DotProduct(rel, dir);
		float d2 = DotProduct(rel, rel) - along * along;
		float r2 = kRadius * kRadius;
		if (d2 >= r2)
			return 0.f;
		float h = sqrtf(r2 - d2);
		float t0 = fmaxf(along - h, 0.f);
		float t1 = fminf(along + h, len);
		return t1 > t0 ? t1 - t0 : 0.f;
	}
}

void BotSmoke::OnSound(edict_t *src, const char *sample)
{
	if (!src || !sample || strcmp(sample, "weapons/sg_explode.wav") != 0)
		return;
	if (POINT_CONTENTS(src->v.origin) == CONTENTS_WATER)
		return;

	Cloud *slot = &g_clouds[0];
	for (Cloud &c : g_clouds)
	{
		if (!c.used)
		{
			slot = &c;
			break;
		}
		if (c.born < slot->born)
			slot = &c;
	}

	slot->grenade.Set(src);
	slot->centre = src->v.origin;
	slot->born = gpGlobals->time;
	slot->gone = 0.f;
	slot->used = true;
}

void BotSmoke::Clear()
{
	for (Cloud &c : g_clouds)
		c = Cloud();
}

float BotSmoke::Clarity(const Vector &from, const Vector &to)
{
	Vector dir = to - from;
	float len = dir.Length();
	if (len < 0.001f)
		return 1.f;
	dir = dir / len;

	float smoked = 0.f;
	for (Cloud &c : g_clouds)
	{
		float density = Density(c);
		if (density > 0.f)
			smoked += density * Smoked(c, from, dir, len);
	}

	float clarity = 1.f - smoked / kOpaque;
	return clarity > 0.f ? clarity : 0.f;
}

bool BotSmoke::AnyInView(const Vector &eye, const Vector &forward, float cosHalfFov)
{
	for (Cloud &c : g_clouds)
	{
		if (Density(c) <= 0.f)
			continue;
		Vector to = c.centre - eye;
		float len = to.Length();
		if (len < kRadius || DotProduct(to, forward) >= cosHalfFov * len)
			return true;
	}
	return false;
}

void BotSmoke::Print()
{
	char line[160];
	int live = 0;
	for (Cloud &c : g_clouds)
	{
		float density = Density(c);
		if (density <= 0.f)
			continue;
		++live;
		snprintf(line, sizeof(line), "  (%.0f,%.0f,%.0f) age=%.1f %s density=%.2f\n", c.centre.x, c.centre.y,
			c.centre.z, gpGlobals->time - c.born, c.grenade.Get() ? "live" : "fading", density);
		SERVER_PRINT(line);
	}
	snprintf(line, sizeof(line), "CrossBot: %d smoke cloud(s)\n", live);
	SERVER_PRINT(line);
}
