#include <extdll.h>
#include <meta_api.h>

#include <cstdio>
#include <string>

#if defined(_WIN32)
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

#include "../game/crossplay.h"
#include "nav.h"

namespace Nav
{

namespace
{

#if defined(_WIN32)
HANDLE g_proc = nullptr;
const char kExe[] = "navgen.exe";
#else
pid_t g_proc = 0;
const char kExe[] = "navgen";
#endif

std::string g_map;
std::string g_failed;
float g_nextPoll = 0.f;

#if defined(_WIN32)

bool Spawn(const char *exe, const char *bsp, const char *nav, const char *log, const char *navDir)
{
	CreateDirectoryA(navDir, nullptr);

	SECURITY_ATTRIBUTES sa = { sizeof(sa), nullptr, TRUE };
	HANDLE out = CreateFileA(log, GENERIC_WRITE, FILE_SHARE_READ, &sa, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
	if (out == INVALID_HANDLE_VALUE)
		return false;

	SIZE_T attrSize = 0;
	InitializeProcThreadAttributeList(nullptr, 1, 0, &attrSize);
	std::string attrBuf(attrSize, '\0');
	LPPROC_THREAD_ATTRIBUTE_LIST attrs = reinterpret_cast<LPPROC_THREAD_ATTRIBUTE_LIST>(&attrBuf[0]);
	bool ok = InitializeProcThreadAttributeList(attrs, 1, 0, &attrSize) &&
		UpdateProcThreadAttribute(attrs, 0, PROC_THREAD_ATTRIBUTE_HANDLE_LIST, &out, sizeof(out), nullptr, nullptr);

	STARTUPINFOEXA si = {};
	si.StartupInfo.cb = sizeof(si);
	si.StartupInfo.dwFlags = STARTF_USESTDHANDLES;
	si.StartupInfo.hStdOutput = out;
	si.StartupInfo.hStdError = out;
	si.lpAttributeList = attrs;

	char cmd[2048];
	snprintf(cmd, sizeof(cmd), "\"%s\" \"%s\" -o \"%s\"", exe, bsp, nav);

	PROCESS_INFORMATION pi = {};
	ok = ok && CreateProcessA(exe, cmd, nullptr, nullptr, TRUE,
		CREATE_NO_WINDOW | IDLE_PRIORITY_CLASS | EXTENDED_STARTUPINFO_PRESENT, nullptr, nullptr,
		&si.StartupInfo, &pi);

	DeleteProcThreadAttributeList(attrs);
	CloseHandle(out);
	if (!ok)
		return false;

	CloseHandle(pi.hThread);
	g_proc = pi.hProcess;
	return true;
}

bool Reap(int &code)
{
	if (WaitForSingleObject(g_proc, 0) != WAIT_OBJECT_0)
		return false;

	DWORD exitCode = 1;
	GetExitCodeProcess(g_proc, &exitCode);
	CloseHandle(g_proc);
	g_proc = nullptr;
	code = static_cast<int>(exitCode);
	return true;
}

#else

bool Spawn(const char *exe, const char *bsp, const char *nav, const char *log, const char *navDir)
{
	mkdir(navDir, 0755);
	if (access(exe, X_OK) != 0)
		return false;

	pid_t pid = fork();
	if (pid < 0)
		return false;

	if (pid == 0)
	{
		int out = open(log, O_WRONLY | O_CREAT | O_TRUNC, 0644);
		if (out >= 0)
		{
			dup2(out, 1);
			dup2(out, 2);
		}
		for (int fd = 3; fd < 1024; ++fd)
			close(fd);
		setpriority(PRIO_PROCESS, 0, 19);
		execl(exe, exe, bsp, "-o", nav, static_cast<char *>(nullptr));
		_exit(127);
	}

	g_proc = pid;
	return true;
}

bool Reap(int &code)
{
	int status = 0;
	pid_t r = waitpid(g_proc, &status, WNOHANG);
	if (r == 0)
		return false;

	code = (r == g_proc && WIFEXITED(status)) ? WEXITSTATUS(status) : -1;
	g_proc = 0;
	return true;
}

#endif

}

void RequestBuild(const char *mapName)
{
	char msg[1400];
	char dir[512];
	snprintf(dir, sizeof(dir), "%s/addons/crossbot", XPlay::HyperDir());

	if (g_proc)
	{
		snprintf(msg, sizeof(msg), "CrossBot: navgen is still building %s, add bots when it finishes.\n", g_map.c_str());
		SERVER_PRINT(msg);
		return;
	}

	if (g_failed == mapName)
	{
		snprintf(msg, sizeof(msg), "CrossBot: navgen already failed on %s, see %s/nav/%s.navgen.log.\n",
			mapName, dir, mapName);
		SERVER_PRINT(msg);
		return;
	}

	char bsp[512];
	if (!XPlay::FindMapBsp(mapName, bsp, sizeof(bsp)))
	{
		snprintf(msg, sizeof(msg), "CrossBot: cannot generate a nav, %s not found.\n", bsp);
		SERVER_PRINT(msg);
		return;
	}

	char exe[600], navDir[600], nav[700], log[700];
	snprintf(exe, sizeof(exe), "%s/%s", dir, kExe);
	snprintf(navDir, sizeof(navDir), "%s/nav", dir);
	snprintf(nav, sizeof(nav), "%s/%s.nav", navDir, mapName);
	snprintf(log, sizeof(log), "%s/%s.navgen.log", navDir, mapName);

	if (!Spawn(exe, bsp, nav, log, navDir))
	{
		g_failed = mapName;
		snprintf(msg, sizeof(msg), "CrossBot: could not start %s.\n", exe);
		SERVER_PRINT(msg);
		return;
	}

	g_map = mapName;
	g_nextPoll = 0.f;
	snprintf(msg, sizeof(msg), "CrossBot: generating %s with navgen, add bots when it finishes.\n", nav);
	SERVER_PRINT(msg);
}

bool PollBuild()
{
	if (!g_proc)
		return false;

	float now = gpGlobals->time;
	if (now < g_nextPoll && now >= g_nextPoll - 1.f)
		return false;
	g_nextPoll = now + 1.f;

	int code = 0;
	if (!Reap(code))
		return false;

	char msg[700];
	if (code != 0)
	{
		g_failed = g_map;
		snprintf(msg, sizeof(msg), "CrossBot: navgen failed on %s (exit %d), see %s/addons/crossbot/nav/%s.navgen.log.\n",
			g_map.c_str(), code, XPlay::HyperDir(), g_map.c_str());
		SERVER_PRINT(msg);
		return false;
	}

	snprintf(msg, sizeof(msg), "CrossBot: navgen finished %s.\n", g_map.c_str());
	SERVER_PRINT(msg);

	const char *mapName = STRING(gpGlobals->mapname);
	if (IsLoaded() || g_map != mapName)
		return false;

	LoadForMap(mapName);
	if (!IsLoaded())
		g_failed = g_map;
	return IsLoaded();
}

}
