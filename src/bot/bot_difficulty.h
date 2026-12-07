#pragma once

struct CBot;

namespace BotDiff
{

enum Tier
{
	DIFF_EASY = 0,
	DIFF_NORMAL,
	DIFF_HARD,
	DIFF_EXPERT,
	DIFF_COUNT,
};

struct Row
{
	const char *name;
	float aimDelay;
	float turnScale;
	float aimGain;
	float oppoInterval;
	float backPeriod;
	int headPct;
	int predictPct;
	bool combatInterrupt;
	bool camp;
	bool ambushOverride;
	bool pickupPriority;
	bool gaussPolicy;
	bool bunnyHop;
	bool grenadeCook;
	bool backstab;
	bool braceMoving;
	bool wallbang;
	float spreadFit;
	float spreadEarly;
	float spreadLate;
	float noticeScale;
	float ringStart;
	float ringMin;
};

constexpr float kDelaySpread = 0.2f;
constexpr float kBackSpread = 1.f / 3.f;

Tier Current();

const Row &Table(Tier tier);

const char *Name(Tier tier);

float Pin(const char *name);

void AimDelay(float &loOut, float &hiOut);

float TurnScale();

float AimGain();

float OppoInterval();

bool BackCheck(float &loOut, float &hiOut);

int HeadPct();

int PredictPct();

bool CombatInterrupt();

bool Camp();

bool AmbushOverride();

bool PickupPriority();

bool GaussPolicy();

bool BunnyHop();

bool GrenadeCook();

bool Backstab();

bool BraceMoving();

bool Wallbang();

float SpreadFit();

void SpreadWait(float &loOut, float &hiOut);

float NoticeScale();

void AimRing(float &startOut, float &minOut);

void AimDelay(const CBot &bot, float &loOut, float &hiOut);

float TurnScale(const CBot &bot);

float OppoInterval(const CBot &bot);

bool BackCheck(const CBot &bot, float &loOut, float &hiOut);

int HeadPct(const CBot &bot);

int PredictPct(const CBot &bot);

bool CombatInterrupt(const CBot &bot);

bool Camp(const CBot &bot);

bool BunnyHop(const CBot &bot);

bool Wallbang(const CBot &bot);

float NoticeScale(const CBot &bot);

void AimRing(const CBot &bot, float &startOut, float &minOut);

void PrintStatus();

}
