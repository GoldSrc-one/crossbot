#pragma once

#include <extdll.h>

namespace BotSmoke
{

void OnSound(edict_t *src, const char *sample);
void Clear();

float Clarity(const Vector &from, const Vector &to);
bool AnyInView(const Vector &eye, const Vector &forward, float cosHalfFov);

void Print();

}
