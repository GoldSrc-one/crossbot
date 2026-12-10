#pragma once

#include <extdll.h>

#include <memory>
#include <vector>

#include "../game/ent_handle.h"
#include "../game/game_profile.h"
#include "../game/weapon_spec.h"
#include "../nav/nav_path.h"
#include "../nav/path_follower.h"
#include "../nav/plan_worker.h"
#include "bot_ability.h"
#include "bot_aim.h"
#include "bot_avoid.h"
#include "bot_break.h"
#include "bot_camp.h"
#include "bot_combat.h"
#include "bot_daze.h"
#include "bot_deploy.h"
#include "bot_directive.h"
#include "bot_fire.h"
#include "bot_fun.h"
#include "bot_goal.h"
#include "bot_grenade.h"
#include "bot_sense.h"
#include "bot_strategic.h"
#include "bot_traits.h"
#include "bot_weapons.h"

struct BotActivation
{
	Vector center;
	float time = 0.f;
};

struct BotItemMemo
{
	CBotEntHandle ent;
	ItemKind kind = ITEM_NONE;
	int areaId = -1;
	float readyTime = 0.f;
	bool respawning = false;
};

struct BotFullMemo
{
	char classname[32] = {};
	float expireTime = 0.f;
};

struct BotRevenge
{
	bool pending = false;
	bool active = false;
	Vector point;
	Vector eye;
	Vector aimForward;
	int areaId = -1;
	int campIndex = -1;
	Vector dest;
	bool hunt = false;
	bool open = false;
	CBotEntHandle prey;
};

struct BotAirmoveArc
{
	std::vector<Vector> points;
	float sampleTime = 0.f;
	float flightTime = 0.f;
	bool landed = false;
	float fallSpeed = 0.f;

	void Clear()
	{
		points.clear();
		sampleTime = 0.f;
		flightTime = 0.f;
		landed = false;
		fallSpeed = 0.f;
	}

	bool Valid() const { return points.size() >= 2 && sampleTime > 0.f; }
};

struct CBot
{
	bool inUse = false;
	int gameDll = -1;
	edict_t *pEdict = nullptr;
	char name[32] = {};

	BotTrait::Set traits;
	CBotEntHandle grudge;
	CBotEntHandle sidekickLeader;
	Vector deathPos;
	bool hasDeathPos = false;
	bool lifeRouted = false;
	float traitImpulseTime = 0.f;
	float banterTime = 0.f;
	bool humanAlive[33] = {};
	edict_t *calloutTarget = nullptr;
	CBotEntHandle crabTarget;
	float crabNextScan = 0.f;
	float crabOnTop = 0.f;
	float crabProgressTime = 0.f;
	float crabBestDist = 0.f;

	bool hasGoal = false;
	Vector goalPoint;

	BotGoal::State goal;
	BotFun::State fun;
	BotStrategic::State strat;

	CBotEntHandle goalItem;
	ItemKind goalItemKind = ITEM_NONE;
	int goalItemArea = -1;
	float goalItemSelectTime = 0.f;
	float nextSelectTime = 0.f;
	float goalItemSeenCheck = 0.f;
	bool goalItemTouched = false;
	bool goalItemDone = false;
	std::vector<BotItemMemo> itemMemo;
	std::vector<BotFullMemo> fullMemo;

	bool chargerActive = false;
	bool chargerPressed = false;
	float chargerStartTime = 0.f;
	float chargerLastGainTime = 0.f;
	float chargerLastValue = 0.f;

	bool wasDead = false;

	BotRevenge revenge;
	BotRevenge nemesisLast;
	BotRevenge nemesisPrev;

	float gravity = 1.f;

	BotInventory inventory;

	std::vector<Nav::Waypoint> waypoints;
	size_t waypointIndex = 0;
	float nextRepathTime = 0.f;
	std::shared_ptr<Nav::PlanJob> search;
	Vector searchGoal;
	Vector searchClampedGoal;
	uint32_t searchStartArea = 0;
	float spawnHoldUntil = 0.f;
	WeaponRangeClass plannedRangeClass = RANGE_NONE;

	NavPlan::PlanProfile followProfile;
	NavFollow::TrackState trackState;

	PmSim::PmPushFn pushFields;

	bool airmoveActive = false;
	bool airmoveCrouch = false;
	float airmoveYaw = 0.f;
	float airmoveSpeed = 0.f;
	float airmoveStartTime = 0.f;
	float airmovePlannedTime = 0.f;
	float airmoveMaxTime = 0.f;
	bool airmoveOverrunLogged = false;
	int airmoveTargetArea = -1;
	int airmoveConnIndex = -1;
	bool airmoveOpportunistic = false;

	BotAirmoveArc airmoveArc;
	float airmoveStrafeSide = 1.f;
	float airmovePeakError = 0.f;
	int airmoveCorrectFrames = 0;

	BotAirmoveArc probeArc;

	std::vector<float> oppoCosts;
	int oppoCostsGoalArea = -1;
	float oppoNextCheck = 0.f;

	bool gaussAiming = false;
	float gaussYaw = 0.f;
	float gaussPitch = 0.f;
	float gaussNextCheck = 0.f;
	float gaussWindowStart = 0.f;
	bool gaussPredictPending = false;
	Vector gaussPredicted;
	float gaussPredictFlight = 0.f;
	float gaussPredictTime = 0.f;

	float bunnyNextCheck = 0.f;
	unsigned int bunnyHops = 0;
	unsigned int bunnyRefuse[5] = { 0, 0, 0, 0, 0 };
	bool bunnyAirborne = false;
	float bunnyStrafeSide = 1.f;

	bool ladderActive = false;
	bool ladderUp = false;
	bool ladderJumpOff = false;
	bool ladderGrabbed = false;
	bool ladderAtTop = false;
	bool ladderCrouch = false;
	float ladderYaw = 0.f;
	float ladderEntryYaw = 0.f;
	float ladderEntrySpeed = 0.f;
	float ladderSpeed = 0.f;
	float ladderDismountYaw = 0.f;
	float ladderDismountZ = 0.f;
	Vector ladderMountPoint;
	Vector ladderExitPoint;
	Vector ladderStallOrigin;
	float ladderReachTime = 0.f;
	float ladderStartTime = 0.f;
	float ladderLeftTime = 0.f;
	float ladderMoveTime = 0.f;
	int ladderStalls = 0;
	int ladderTargetArea = -1;
	int ladderConnIndex = -1;
	bool ladderBail = false;
	int ladderBlockEnt = 0;
	float ladderBlockTime = 0.f;

	bool rideActive = false;
	bool rideCrouch = false;
	bool rideUp = false;
	float rideStartTime = 0.f;
	float rideDeadline = 0.f;
	float rideArriveZ = 0.f;
	float rideExitYaw = 0.f;
	Vector ridePoint;
	int rideTargetArea = -1;
	int rideConnIndex = -1;
	size_t rideWpIndex = 0;
	size_t rideFloorWp = 0;

	bool activationActive = false;
	bool activationPressed = false;
	float activationStartTime = 0.f;
	float activationHoldUntil = 0.f;
	std::vector<BotActivation> activationMemo;

	BotAim::State aim;
	BotAvoid::State avoid;
	BotBreak::State brk;
	BotCamp::State camp;
	BotCombat::State combat;
	BotDaze::State daze;
	BotDeploy::State deploy;
	BotSense::State sense;
	BotFire::State fire;
	BotGrenade::State grenade;
	BotAbility::State ability;
	BotDirective::State directive;
	BotFire::Carry weaponCarry;

	bool fallTelemetryLogged = false;

	std::vector<Vector> traceLog;

	float lastProgressTime = 0.f;
	float lastProgressS = 0.f;
	int stallRepaths = 0;
	Vector stallOrigin;
	int stuckGiveUps = 0;
	Vector stuckOrigin;
	float stuckTime = 0.f;

	Vector lastOrigin;
	bool hasLastOrigin = false;

	int currentAreaId = -1;

	std::vector<uint32_t> plannedAreaPath;
	std::vector<uint32_t> plannedConnPath;
	std::vector<uint32_t> visitedAreaPath;

	Nav::HurtLog hurt;
	int hurtConn = -1;
	int hurtAreaId = -1;
	float hurtLastHealth = 0.f;

	float pathStartTime = 0.f;

	float estimatedArrivalTime = 0.f;

	Vector desiredAngles;

	float moveForward = 0.f;
	float moveSide = 0.f;
	float lineSide = 0.f;
};

