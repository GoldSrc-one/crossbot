#pragma once

#ifndef MAX_QPATH
#define MAX_QPATH 64
#endif

#ifndef MAX_EDICTS
#define MAX_EDICTS 2048
#endif

#ifndef CROSSPLAY_API
#ifdef _WIN32
#define CROSSPLAY_API __declspec(dllimport)
#pragma comment( lib, "crossplay" )
#else
#define CROSSPLAY_API //linux: link against crossplay_i386.so
#endif
#define CROSSPLAY_BEGIN namespace CrossPlay { extern "C" {
#define CROSSPLAY_END } }
#else
#define CROSSPLAY_BEGIN extern "C" {
#define CROSSPLAY_END }
#endif

struct edict_s;

CROSSPLAY_BEGIN
	const int maxGameDlls = 16;
	CROSSPLAY_API extern int gNumGameDlls;
	CROSSPLAY_API extern char gGameDirs[maxGameDlls][MAX_QPATH];
	CROSSPLAY_API extern int gEntityOwners[MAX_EDICTS];
	class CBaseEntity;
	CROSSPLAY_API extern CBaseEntity* gEntityObjects[maxGameDlls][MAX_EDICTS];

	CROSSPLAY_API void GameContext(int iGameDll, void (*callback)(void* callbackContext), void* callbackContext);
	//switches only pEdict's private data; the callback must not reach game code that touches other entities
	CROSSPLAY_API void GameContextSingle(int iGameDll, struct edict_s* pEdict, void (*callback)(void* callbackContext), void* callbackContext);
CROSSPLAY_END
