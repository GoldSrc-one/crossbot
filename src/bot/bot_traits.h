#pragma once

#include <bitset>
#include <cstddef>
#include <string>
#include <vector>

#include "../nav/nav_path.h"

struct CBot;

namespace BotTrait
{

enum Trait
{
	ANXIOUS = 0,
	FEARLESS,
	CAMPER,
	RUSHER,
	WALKER,
	LONER,
	SIDEKICK,
	MARKSMAN,
	POINTMAN,
	NEMESIS,
	SLASHER,
	OBSERVANT,
	BLIND,
	DEAF,
	SHARPEYED,
	SHARPEARED,
	STUBBORN,
	FORGETFUL,
	DRIVEN,
	HIGHPING,
	OBLIVIOUS,
	GAMEPAD,
	TOURIST,
	BHOPPER,
	CROUCHER,
	JUMPER,
	SHITTALKER,
	SUPPORTIVE,
	GRENADIER,
	ZIGZAGGER,
	HEADCRAB,
	HEADHUNTER,
	GRUDGE,
	TRIGGERHAPPY,
	PARKOUR,
	RADIOMAN,
	TAGGER,
	LANTERN,
	ORBITER,
	TRAIT_COUNT
};

using Set = std::bitset<TRAIT_COUNT>;

bool Enabled();

bool Has(const CBot &bot, Trait trait);

const char *Name(Trait trait);

void Load();

const std::vector<std::string> &Names();

Set ForName(const char *name);

void Describe(const Set &traits, char *out, size_t size);

void PrintStatus();

void NoteDeath(CBot &bot);

void OnRespawn(CBot &bot);

void Upkeep(CBot &bot);

void Callout(CBot &bot, const char *what);

void NoteFriendDeath(CBot &bot, const CBot &dead);

void ApplyMove(CBot &bot, float &fmove, float &smove, unsigned short &buttons, unsigned char &impulse);

const Nav::HurtLog *PlanHurt(const CBot &bot);

void Route(CBot &bot, const Nav::NavMesh &mesh);

}
