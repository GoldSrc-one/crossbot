# Traits

A trait is a per-bot personality switch. The difficulty tier (`doc/difficulty.md`) is server-wide; traits
are the only per-bot variation in behaviour. This file owns the trait list, how a bot gets its traits,
and how a trait meets a difficulty pin.

Source: `src/bot/bot_traits.cpp` (`BotTrait`), plus one hook per trait at the site listed below.

## Personas: a name brings its traits

`addons/crossbot/personas.json` maps a bot name to a list of trait names:

```json
{ "Anxious": ["anxious"], "Camper": ["camper", "marksman"] }
```

- `BotTrait::Load` reads it on every `ServerActivate`, so an edit lands on the next map.
- `BotManager::AddBot` looks the name up with `crossbot_name_prefix` stripped, so a name given to
  `crossbot_add` gets the same traits as a randomly picked one. With no name, `PickRandomName` draws a
  key from the file. A name not in the file has no traits.
- An unknown trait string prints a warning at load and is skipped. Names match case-insensitively.
- The set is a `std::bitset<TRAIT_COUNT>` on `CBot::traits`: there are more than 32 traits.
- The shipped file has one placeholder persona per trait, named after it.

`crossbot_traits 0` makes `BotTrait::Has` answer false for every bot without forgetting the sets.
`scripts/test_server_start.ps1` sets it from `-Traits` (default 0), so the nav, fire and deploy sweeps
run neutral bots. `crossbot_traits_status` prints each bot's set.

## A trait overrides the tier, a pin overrides the trait

Every trait that changes a difficulty knob goes through a bot-taking overload in `BotDiff`
(`AimDelay(bot, ..)`, `NoticeScale(bot)`, `Camp(bot)` and so on). Each one returns the plain tier value
when its cvar is pinned (`>= 0`), so an operator pin still wins over every bot. The global accessors and
`crossbot_difficulty_status` stay tier-only.

## The traits

Perception and aim:

| trait | effect | site |
|---|---|---|
| `blind` | notice x3; registers a gunfire event with p = 1/3 (events have no radius to shrink) | `BotDiff::NoticeScale(bot)`, `BotSense::Notice` |
| `sharpeyed` | notice / 1.5 | `BotDiff::NoticeScale(bot)` |
| `oblivious` | notice x2 | `BotDiff::NoticeScale(bot)` |
| `deaf` | hearing radius / 3 | `BotSense::Hear` |
| `sharpeared` | hearing radius x1.5, and wall-bangs at any tier | `BotSense::Hear`, `BotDiff::Wallbang(bot)` |
| `observant` | back-check period x0.5; on easy, where it is off, starts from normal's 2.0 | `BotDiff::BackCheck(bot, ..)` |
| `highping` | aim delay x2, still capped by `BotAim::kMaxDelay` (0.5) | `BotDiff::AimDelay(bot, ..)` |
| `gamepad` | turn scale x0.5 | `BotDiff::TurnScale(bot)` |
| `orbiter` | aim ring starts at 3x the tier radius, same shrink rate and floor | `BotDiff::AimRing(bot, ..)` |
| `headhunter` | head first on every engagement (still falls back to the body when the head trace is blocked) | `BotDiff::HeadPct(bot)` |
| `triggerhappy` | predicts through cover with p >= 0.9 at any tier | `BotDiff::PredictPct(bot)` |
| `grudge` | the player who killed it wins the vision pick whenever visible, until it kills them back | `UpdateVision`, `BotTrait::Upkeep` |

Movement and combat:

| trait | effect | site |
|---|---|---|
| `walker` | drive capped at 0.52 x maxspeed, except on jumps, airmoves, launch waypoints and headcrab runs | `BotTrait::ApplyMove` |
| `bhopper` | bunnyhop at any tier | `BotDiff::BunnyHop(bot)` |
| `parkour` | opportunistic-jump throttle x0.25, gain threshold / 2 | `BotDiff::OppoInterval(bot)`, `BotOppo::TryJump` |
| `croucher` / `jumper` | holds duck / jumps on the ground while `combat.active`, driving or not; the jumper waits while `BotFire::Footing` holds (bracing, a brace or airborne hold, or a shot going out this frame), so it fires, jumps, holds in the air where the game punishes it (`doc/combat.md`, "The airborne gate"), lands and fires | `BotTrait::ApplyMove` |
| `driven` | combat never takes movement over (expert's behaviour) | `BotDiff::CombatInterrupt(bot)` |
| `zigzagger` | the combat probe goes along its right vector, opposite to the enemy's sideways velocity; keeps its side below 40 u/s | `UpdateProbe` |
| `slasher` | a duel (melee pick plus `DuelDrive`) starts when the enemy is within `256 - 128 * d`, `d` the dot of the enemy's forward with the direction to the bot: 128 facing, 256 side-on, 384 from behind | `SlasherReach`, `UpdateDuel` |
| `grenadier` | throws first in `PickChoice`, primes every off-hand chance, all throw cooldowns / 3, deploy retry / 2 | `PickChoice`, `BotGrenade`, `HeardCooldown`, `BotDeploy::TryStart` |
| `marksman` / `pointman` | +1 weapon score for LONG / CLOSE weapons, range bias forced long / close; marksman snipes even as the teammate closest to the target, pointman never snipes | `WeaponScore`, `Bot_RangeBias`, `Snipe` |
| `tagger` | `impulse 201` once a second | `BotTrait::ApplyMove` |
| `lantern` | `impulse 100` once a second while the light is off, which also lights it for every enemy; off means neither `EF_DIMLIGHT` (flashlight) nor `EF_BRIGHTLIGHT` (OP4's night vision, `FlashlightIsOn` in gearbox `player.cpp`) is set | `BotTrait::ApplyMove` |
| `headcrab` | see below | `BotHeadcrab::Run` |

Routing and goals:

| trait | effect | site |
|---|---|---|
| `anxious` | carefulness = `crossbot_careful` regardless of readiness; never charges a scare | `Bot_Carefulness`, `BotCamp::Consider` |
| `fearless` | carefulness 0; never hides from a scare | `Bot_Carefulness`, `BotCamp::Consider` |
| `camper` | camps at any tier, camp route budget x3, every hold x3, a scare lasts 3 s | `BotCamp` |
| `forgetful` | plans with no hurt log and ignores friends' deaths | `BotTrait::PlanHurt`, death block |
| `loner` | plans with its hurt log plus 60 hp on the area of every other live player | `BotTrait::PlanHurt` |
| `nemesis` | revenge, harder: below | `BotGoal::NoteDeath`, `Select`, `OnRepathFailed` |
| `rusher` | first goal of a life: the cheapest enemy-team spawn; free-for-all, or a team map with no team spawns (HL teamplay): the route-farthest `info_player_deathmatch` | `BotTrait::Route` |
| `stubborn` | first goal of a life: where it last died | `BotTrait::Route` |
| `tourist` | first goal of a life, then 2 selections in 3: a random reachable area | `BotTrait::Route` |
| `sidekick` | follows the nearest live teammate; free-for-all: its last attacker, kept across deaths | `BotTrait::Route` |

Brain (needs a key and a human, `doc/brain.md`):

| trait | effect |
|---|---|
| `shittalker` | a human it kills gets one all-chat line (`banter_kill`) |
| `supportive` | a human who kills it gets one all-chat line (`banter_death`) |
| `radioman` | calls out first sight of an enemy, taking fire, a teammate dying within 1024, reaching or failing an objective: a radio command or a spoken line, or team chat in a game with no radio (`radio_callout`) |

### Route traits are directives

`BotTrait::Route` runs in `Bot_MoveNav` when the bot has no goal, no directive and its spawn hold is over,
and issues a one-step directive (`STEP_GO` or `STEP_FOLLOW`). It reuses the directive tier instead of a new
goal kind: arrival, failure, expiry, release on death and preemption by a brain order already work there.
It does nothing while `BotStrategic::AnyUrgent` (a planted bomb or any rank >= `kRankDeliver` intent), so a
tourist still defuses.

### Nemesis

Revenge (`doc/goals.md`, "Revenge") with three changes for a nemesis bot:

- Any player attacker qualifies, not only the tracked enemy; the point is the killer's origin when it
  was not tracked.
- A death that does not qualify re-arms the last qualifying latch (`CBot::nemesisLast`), so it keeps
  going back every life.
- Revenge is primary whenever the target is not urgent, not only on gather or roam targets. When no
  unseen route exists, it falls back once to the latch before (`CBot::nemesisPrev`).

### Headcrab

Every 0.5 s it picks the nearest crouched (`FL_DUCKING`) live player within 768 with room for a standing
hull above the head, at any time, combat included, except while a brain order holds it in place. A pick
leaves any camp hold. It drives straight at the target. Within 96 units it simulates a crouch-jump
(`Bot_SimulateAirmoveArc`, duck hull, world only) and jumps when the arc's feet are above the head top
where the arc first comes within 32 units. It holds duck in the air.

The jump is always a crouch-jump. In the air it lifts the feet 18 units. In DoD (`PM_Jump`) a standing
jump rises `15 + 30 * min(stamina, 60) / 60` units, so a tired bot reaches only 15. A ducking jump always
gets the full 268 impulse (45 units). A crouched head is 34 units above a standing bot's feet.
Leaving the camp hold matters in DoD: the bipod code (`CDODProfile`) freezes any bot that holds an MG
camp. It drops a
target that stands, dies, gets away, or gives no 8-unit progress for 4 s (and then waits 5 s).

On top (its ground entity is the player, or within 1 s of that and still over the head) it drives with
the player's horizontal velocity plus 4 x the offset to the player's origin, so it stays over a moving
player. Out of combat it presses duck and jump on every landing, which lets the player underneath stand
and walk up slopes.

Measured with `crossbot_fire 0`, positions sampled from `crossbot_camp_status` (2026-12-07):

- crossfire, 4 `croucher` bots, 240 s: one landing in the first 10 s, then on top for the whole run.
- stalkyard, 3 `croucher` + 3 `camper`, 180 s: 8 picks, 3 landings, on top in 6 of 9 samples taken every
  20 s. 5 drops were "no way up": the approach is a straight line with no path.
- crossfire, 6 `camper` bots, 240 s: 10 crouched camp holds, 2 picks, 1 landing. A camper ends its hold
  when no *known* contact closes in, so an unseen headcrab does not keep it crouched.

- crossfire (valve + dod), 1 dod headcrab, 4 valve `croucher` bots, 180 s (2026-12-09): one "no way up", then a
  landing held to the end.
- stalkyard, 4 `croucher`, 150 s, crouch-jump: 3 picks, 2 landings.

A `croucher` is the reliable target: it holds duck through combat, and the headcrab is its enemy.

## Banter jobs

Brain banter is a direct job (`BrainWorker::Job::direct`): no JEV gate, its own system prompt from
`brain.json` (`prompts.banter_kill`, `banter_death`, `radio_callout`, all optional) and a tool list
filtered from `prompts.tools` to `say`, `radio` + `speak`, or `say_team`. Results apply only to the bot
the job was for. Each bot waits 10 s between banter jobs, at most 4 are in flight, and none start while
the brain is dormant.
