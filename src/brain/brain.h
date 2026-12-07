#pragma once

#include <string>

struct CBot;

namespace Brain
{

enum BanterKind
{
	BANTER_KILL = 0,
	BANTER_DEATH,
	BANTER_CALLOUT,
};

void Banter(CBot &bot, BanterKind kind, const char *what);

void RegisterCvars();

void OnMapStart();

void OnMapEnd();

void Frame();

void Shutdown();

void PrintStatus();

void Reload();

void Unignore(const char *name);

void IgnorePlayer(const char *name, float seconds);

bool Hears(int userid);

std::string TraceDir();

}
