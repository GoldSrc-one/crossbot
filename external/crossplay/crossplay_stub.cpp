// Link-time stand-in for crossplay_i386.so (CI builds, like crossplay.lib on Windows):
//   g++ -m32 -shared -fPIC -Wl,-soname,crossplay_i386.so -o crossplay_i386.so crossplay_stub.cpp
// crossbot_mm.so records only the soname; the server resolves these against the real crossplay_i386.so it already loaded.
#define CROSSPLAY_API
#include "crossplay_api.h"

CROSSPLAY_BEGIN
	int gNumGameDlls;
	char gGameDirs[maxGameDlls][MAX_QPATH];
	int gEntityOwners[MAX_EDICTS];
	CBaseEntity* gEntityObjects[maxGameDlls][MAX_EDICTS];

	void GameContext(int, void (*)(void*), void*) {}
	void GameContextSingle(int, struct edict_s*, void (*)(void*), void*) {}
CROSSPLAY_END
