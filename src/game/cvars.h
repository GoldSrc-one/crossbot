#pragma once

#include <extdll.h>

cvar_t *CBotCvar(const char *name);

void CBotCvarReset();

float CBotCvarFloat(const char *name);

const char *CBotCvarString(const char *name);
