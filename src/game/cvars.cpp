#include <extdll.h>
#include <meta_api.h>

#include <cstdint>
#include <cstring>

#include "cvars.h"

namespace
{
	constexpr size_t kSlots = 256;
	constexpr size_t kNameLen = 64;

	// Keyed by the name pointer; the copy verifies it, since a pointer can be reused for another
	// name. A miss is cached too (cvar == nullptr): the engine scans every cvar to find nothing.
	struct Slot
	{
		const char *key = nullptr;
		cvar_t *cvar = nullptr;
		char name[kNameLen];
	};

	Slot g_slots[kSlots];

	size_t Hash(const char *name)
	{
		return (reinterpret_cast<uintptr_t>(name) >> 2) & (kSlots - 1);
	}

	cvar_t *Fill(Slot &slot, const char *name)
	{
		cvar_t *cvar = g_engfuncs.pfnCVarGetPointer(name);
		if (strlen(name) < kNameLen)
		{
			slot.key = name;
			slot.cvar = cvar;
			strcpy(slot.name, name);
		}
		return cvar;
	}
}

cvar_t *CBotCvar(const char *name)
{
	if (!name)
		return nullptr;

	size_t h = Hash(name);
	for (size_t probe = 0; probe < kSlots; ++probe)
	{
		Slot &slot = g_slots[(h + probe) & (kSlots - 1)];
		if (slot.key == name)
			return strcmp(slot.name, name) == 0 ? slot.cvar : Fill(slot, name);
		if (!slot.key)
			return Fill(slot, name);
	}
	return g_engfuncs.pfnCVarGetPointer(name);
}

void CBotCvarReset()
{
	for (Slot &slot : g_slots)
		slot.key = nullptr;
}

float CBotCvarFloat(const char *name)
{
	cvar_t *cvar = CBotCvar(name);
	return cvar ? cvar->value : 0.f;
}

const char *CBotCvarString(const char *name)
{
	cvar_t *cvar = CBotCvar(name);
	return cvar && cvar->string ? cvar->string : "";
}
