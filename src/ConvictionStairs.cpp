// ConvictionStairs v3 - Ultimate ASI Loader plugin for Splinter Cell: Conviction (PC, 32-bit).
// Makes characters walk up and down stairs with the body moving along a smooth ramp.
//
// Builds: retail 1.04 (the addresses below) and the Ubisoft Connect 2015 build (scc::VA, see Game layout);
// any other build is left alone.
//
// What the game does (Conviction_game.exe, image base 0x400000):
//   CSCAnimModel (vtable 0x10DAB54) update 0x83BE5C (called at 0x840B1C, thiscall(pose = model+0x100,
//   double time), ret 0xC) places the mesh root at the collision cylinder's base
//   T = Pawn.Location.Z - CollisionHeight and adds a smoothed offset to the root Z at pose+0xD0:
//   * normal path: m_characterHeightSmoother (model+0xCE4) chases T through the spring 0x454FFD
//     (called at 0x83C97F; k = 300 player, 150 NPC, c = 1.4 sqrt(k));
//   * root-influence path: while CIKSocketAnimModel sockets (crouch floor-foot IK at controller
//     +0x1678/+0x167C, created when 0x6FD0BC sees model+0xCC5 m_bEnableFeetIK in a crouch state, and
//     other IK sockets) add root influences (model+0x10F0), a vector smoother is used instead.
//   On stairs the cylinder base jumps one step at a time (the log showed slopes of 0.6..0.9 with a
//   35-unit radius). The vanilla spring trails it: ~30 units low going up, ~40 high going down.
//
// v3 (v1 eased each jump, v2 replaced the spring and clamped; both showed visible snaps):
//   The update is wrapped. The game computes its pose as usual; afterwards, on stairs, the root Z
//   is blended toward a ramp follower:
//     slope = rise / run over the last SlopeWindow units of horizontal travel (step jumps included)
//     H    += slope * ds;  H += (T - H) * a,  a from ds / FollowDistance and dt / SettleTime
//     want  = H - FootBias * |slope| * CollisionRadius   (a flat-bottomed cylinder rests on the
//             higher step; this puts the body over the step under the pawn's centre)
//   The blend weight follows |slope| (FlatSlope..StairSlope) and changes at BlendSpeed per second,
//   so leaving / entering stairs and switching between the game's two paths stays continuous.
//   On stairs, crouch floor-foot IK is switched off (model+0xCC5 = 0) and restored off the stairs.
//   Visual only, but the mesh pose feeds bone positions, so co-op peers should run the same build
//   (Conviction.Sync gives the guest the host's INI values). The LiveReload watcher is off while
//   networked.
//   Crouch foot IK is only put back on the model the plugin switched it off on, while that model is
//   still being updated for the same actor. An entry dropped from the table, or one whose model now
//   belongs to another actor (freed and reused memory), is forgotten without writing to the model.

#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <math.h>
#include <float.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <share.h>
#include "scc.h"

using scc::g_ini;
using scc::ReadFloat;
using scc::IniTime;
using scc::IsGameProcess;

namespace {

char g_dir[MAX_PATH];
FILE* g_log = nullptr;
SRWLOCK g_logLock = SRWLOCK_INIT;
volatile LONG g_logLines = 0;
constexpr LONG kMaxLogLines = 6000;

void Log(const char* fmt, ...) {
    if (!g_log) return;
    if (InterlockedIncrement(&g_logLines) > kMaxLogLines) return;
    AcquireSRWLockExclusive(&g_logLock);
    SYSTEMTIME t;
    GetLocalTime(&t);
    fprintf(g_log, "[%02d:%02d:%02d.%03d] ", t.wHour, t.wMinute, t.wSecond, t.wMilliseconds);
    va_list ap;
    va_start(ap, fmt);
    vfprintf(g_log, fmt, ap);
    va_end(ap);
    fputc('\n', g_log);
    fflush(g_log);
    ReleaseSRWLockExclusive(&g_logLock);
}

float Clamp(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
float Sat(float v) { return Clamp(v, 0.f, 1.f); }

// ---------------------------------------------------------------------------------------------
// Settings
// ---------------------------------------------------------------------------------------------
struct Settings {
    bool enable = false;
    bool playerOnly = false;         // only player pawns (Pawn+0x64 & 0x100000)
    float slopeWindow = 80.f;        // units of horizontal travel the slope is measured over
    float slopeSmooth = 32.f;        // ... then eased in over this much travel (no jump per step)
    float followDistance = 48.f;     // the ramp closes the gap to the cylinder base over this travel
    float settleTime = 0.5f;         // ... and over this much time
    float footBias = 0.8f;           // lower by FootBias * |slope| * CollisionRadius
    float stairSlope = 0.2f;         // |slope| where the ramp takes over fully
    float flatSlope = 0.06f;         // |slope| below which the game is left alone
    float blendSpeed = 3.f;          // blend weight change per second
    float limit = 64.f;              // safety: ramp never more than this from the cylinder base
    float snapDistance = 80.f;       // bigger jumps (teleports, loads) reset
    bool crouchFeetIKOnStairs = false;
    bool debug = true;
};
Settings g_s;  // under g_lock
SRWLOCK g_lock = SRWLOCK_INIT;
FILETIME g_iniTime{};                  // under g_loadLock
SRWLOCK g_loadLock = SRWLOCK_INIT;     // one reload at a time (Worker and ConvictionReload)

void LoadSettings(bool log) {
    Settings s;
    const char* S = "Stairs";
    s.enable = GetPrivateProfileIntA(S, "Enable", 0, g_ini) != 0;
    s.playerOnly = GetPrivateProfileIntA(S, "PlayerOnly", 0, g_ini) != 0;
    s.slopeWindow = Clamp(ReadFloat(S, "SlopeWindow", s.slopeWindow), 8.f, 1000.f);
    s.slopeSmooth = Clamp(ReadFloat(S, "SlopeSmooth", s.slopeSmooth), 0.f, 1000.f);
    s.followDistance = Clamp(ReadFloat(S, "FollowDistance", s.followDistance), 1.f, 1000.f);
    s.settleTime = Clamp(ReadFloat(S, "SettleTime", s.settleTime), 0.01f, 10.f);
    s.footBias = Clamp(ReadFloat(S, "FootBias", s.footBias), -2.f, 3.f);
    s.stairSlope = Clamp(ReadFloat(S, "StairSlope", s.stairSlope), 0.01f, 5.f);
    s.flatSlope = Clamp(ReadFloat(S, "FlatSlope", s.flatSlope), 0.f, s.stairSlope * 0.99f);
    s.blendSpeed = Clamp(ReadFloat(S, "BlendSpeed", s.blendSpeed), 0.1f, 100.f);
    s.limit = Clamp(ReadFloat(S, "Limit", s.limit), 1.f, 500.f);
    s.snapDistance = Clamp(ReadFloat(S, "SnapDistance", s.snapDistance), 1.f, 1000.f);
    s.crouchFeetIKOnStairs = GetPrivateProfileIntA(S, "CrouchFeetIKOnStairs", 0, g_ini) != 0;
    s.debug = GetPrivateProfileIntA(S, "DebugLog", 1, g_ini) != 0;
    AcquireSRWLockExclusive(&g_lock);
    g_s = s;
    ReleaseSRWLockExclusive(&g_lock);
    if (log)
        Log("Settings: Enable=%d PlayerOnly=%d SlopeWindow=%.0f SlopeSmooth=%.0f FollowDistance=%.0f SettleTime=%.2f "
            "FootBias=%.2f StairSlope=%.2f FlatSlope=%.2f BlendSpeed=%.1f Limit=%.0f SnapDistance=%.0f "
            "CrouchFeetIKOnStairs=%d DebugLog=%d",
            s.enable, s.playerOnly, s.slopeWindow, s.slopeSmooth, s.followDistance, s.settleTime, s.footBias, s.stairSlope,
            s.flatSlope, s.blendSpeed, s.limit, s.snapDistance, s.crouchFeetIKOnStairs, s.debug);
}

// ---------------------------------------------------------------------------------------------
// Game layout: scc::VA(retail 1.04, Ubisoft Connect 2015), 0 on any other build (Install refuses it)
// ---------------------------------------------------------------------------------------------
const DWORD kUpdateFn = scc::VA(0x83BE5C, 0x83C013);
const DWORD kUpdateSite = scc::VA(0x840B1C, 0x840CD3);  // E8 -> kUpdateFn
constexpr DWORD kActorOfs = 0xC68;        // CSCAnimModel::m_pActor
constexpr DWORD kFeetIKOfs = 0xCC5;       // CSCAnimModel::m_bEnableFeetIK
constexpr DWORD kInflCount = 0x10F8;      // CSCAnimModel::m_rgRootInfluences.Num
constexpr DWORD kRootZ = 0xD0;            // in the pose passed to the update
constexpr DWORD kPawnFlags = 0x64;        // & 0x100000: player pawn
constexpr DWORD kPlayerFlag = 0x100000;
constexpr DWORD kPhysics = 0x53;          // byte, 1 = PHYS_Walking
constexpr DWORD kLocation = 0x94;
constexpr DWORD kCollisionRadius = 0x274;
constexpr DWORD kCollisionHeight = 0x278;

using UpdateFn = void(__thiscall*)(BYTE* model, BYTE* pose, DWORD t0, DWORD t1);
const UpdateFn VanillaUpdate = reinterpret_cast<UpdateFn>(kUpdateFn);

// push [ebp+0C]; fstp [esp+24]; lea eax,[ebx+100h]; push [ebp+8]; mov ecx,ebx; push eax; call
const BYTE kUpdateSiteBytes[] = {0xFF, 0x75, 0x0C, 0xD9, 0x5C, 0x24, 0x24, 0x8D, 0x83, 0x00, 0x01, 0x00,
                                 0x00, 0xFF, 0x75, 0x08, 0x8B, 0xCB, 0x50, 0xE8};
const BYTE kUpdateFnBytes[] = {0x55, 0x8D, 0x6C, 0x24, 0x94, 0x81, 0xEC, 0x94, 0x00, 0x00, 0x00, 0x53, 0x8B, 0xD9};

// ---------------------------------------------------------------------------------------------
// Per-model state (anim updates run on several threads; all access under g_lock)
// ---------------------------------------------------------------------------------------------
constexpr int kBins = 64;
constexpr float kBinTravel = 4.f;

struct Entry {
    const BYTE* model;
    const BYTE* actor;
    unsigned lastUse;
    bool valid;
    double prevTime;
    float prevX, prevY, prevT;
    float binDs[kBins], binDz[kBins];
    int binHead, binCount;
    float curDs, curDz, sumDs, sumDz;
    float slope;       // signed rise / run over the window
    float ss;          // slope eased over SlopeSmooth units of travel (used everywhere)
    float H;           // ramp height (absolute)
    float w;           // blend weight 0 = game, 1 = ramp
    bool feetIKOff;
    bool visValid;
    float prevVis;     // last shown root height relative to... absolute (for jump stats)
    // diagnostics
    float wTime, wGameLo, wGameHi, wOutLo, wOutHi, wJump, wWMax, wSlopeMin, wSlopeMax;
    int wInfl, wFrames, wIKOff;
};
constexpr int kTable = 4096, kProbe = 8;
Entry g_tab[kTable];
unsigned g_useClock = 0;

// An evicted entry that had cleared the model's feet IK puts it back, if the model is still a live
// CSCAnimModel of the same actor (checked under SEH: it may be freed, or its memory reused).
const DWORD kAnimModelVtbl = scc::VA(0x010DAB54, 0x010DABF4);
void RestoreEvicted(const Entry* e) {
    if (!e->model || !e->feetIKOff || !e->actor) return;
    BYTE* m = const_cast<BYTE*>(e->model);
    __try {
        if (*reinterpret_cast<const DWORD*>(m) == kAnimModelVtbl &&
            *reinterpret_cast<const BYTE* const*>(m + kActorOfs) == e->actor)
            m[kFeetIKOfs] = 1;
    } __except (EXCEPTION_EXECUTE_HANDLER) {
    }
}

Entry* Find(const BYTE* model) {
    unsigned h = (static_cast<unsigned>(reinterpret_cast<UINT_PTR>(model)) >> 3) * 2654435761u;
    int base = static_cast<int>(h >> 20) & (kTable - 1);
    Entry* victim = nullptr;
    for (int i = 0; i < kProbe; ++i) {
        Entry* e = &g_tab[(base + i) & (kTable - 1)];
        if (e->model == model) return e;
        if (!victim || !e->model || (victim->model && e->lastUse < victim->lastUse)) victim = e;
    }
    RestoreEvicted(victim);
    memset(victim, 0, sizeof(*victim));
    victim->model = model;
    return victim;
}

void ResetSlope(Entry* e) {
    e->binHead = e->binCount = 0;
    e->curDs = e->curDz = e->sumDs = e->sumDz = 0.f;
    e->slope = 0.f;
    e->ss = 0.f;
}

void UpdateSlope(Entry* e, const Settings& cfg, float ds, float dz) {
    e->curDs += ds;
    e->curDz += dz;
    if (e->curDs >= kBinTravel) {
        if (e->binCount == kBins) {
            int old = (e->binHead - e->binCount + kBins) % kBins;
            e->sumDs -= e->binDs[old];
            e->sumDz -= e->binDz[old];
            --e->binCount;
        }
        e->binDs[e->binHead] = e->curDs;
        e->binDz[e->binHead] = e->curDz;
        e->binHead = (e->binHead + 1) % kBins;
        ++e->binCount;
        e->sumDs += e->curDs;
        e->sumDz += e->curDz;
        e->curDs = e->curDz = 0.f;
        while (e->binCount > 1) {
            int old = (e->binHead - e->binCount + kBins) % kBins;
            if (e->sumDs - e->binDs[old] < cfg.slopeWindow) break;
            e->sumDs -= e->binDs[old];
            e->sumDz -= e->binDz[old];
            --e->binCount;
        }
    }
    float ds_ = e->sumDs + e->curDs, dz_ = e->sumDz + e->curDz;
    e->slope = dz_ / (ds_ > cfg.slopeWindow ? ds_ : cfg.slopeWindow);
}

bool IsPlayer(const BYTE* actor) { return (*reinterpret_cast<const DWORD*>(actor + kPawnFlags) & kPlayerFlag) != 0; }

void SetFeetIK(Entry* e, BYTE* model, bool off) {
    BYTE* feet = model + kFeetIKOfs;
    if (off && !e->feetIKOff && *feet) {
        *feet = 0;
        e->feetIKOff = true;
    } else if (!off && e->feetIKOff) {
        *feet = 1;
        e->feetIKOff = false;
    }
}

// ---------------------------------------------------------------------------------------------
// Update wrapper (call at 0x840B1C; thiscall, 3 stack dwords, ret 0xC)
// ---------------------------------------------------------------------------------------------
void __fastcall WrapUpdate(BYTE* model, void*, BYTE* pose, DWORD t0, DWORD t1) {
    const BYTE* actor = *reinterpret_cast<const BYTE* const*>(model + kActorOfs);
    float* rootZ = reinterpret_cast<float*>(pose + kRootZ);
    float preZ = *rootZ;
    int infl = *reinterpret_cast<const int*>(model + kInflCount);

    VanillaUpdate(model, pose, t0, t1);
    if (!actor) return;

    AcquireSRWLockExclusive(&g_lock);
    const Settings& cfg = g_s;
    Entry* e = Find(model);
    e->lastUse = ++g_useClock;
    bool player = IsPlayer(actor);
    bool active = cfg.enable && !(cfg.playerOnly && !player);
    bool walking = actor[kPhysics] == 1;

    double now;
    DWORD tw[2] = {t0, t1};
    memcpy(&now, tw, sizeof(now));
    const float* loc = reinterpret_cast<const float*>(actor + kLocation);
    float x = loc[0], y = loc[1];
    float T = loc[2] - *reinterpret_cast<const float*>(actor + kCollisionHeight);
    float gameZ = *rootZ;
    float gameOff = gameZ - preZ;  // what the game added this update
    bool sane = _finite(x) && _finite(y) && _finite(T) && _finite(gameOff) && _finite(now);

    if (!active || !walking || !sane || e->actor != actor) {
        // Another actor: the model at this address is a new one (the flag was about the old one).
        if (e->actor != actor) e->feetIKOff = false;
        e->actor = actor;
        e->valid = false;
        e->w = 0.f;
        e->visValid = false;
        SetFeetIK(e, model, false);
        ReleaseSRWLockExclusive(&g_lock);
        return;
    }

    float dt = 0.f, ds = 0.f, dz = 0.f;
    if (!e->valid) {
        ResetSlope(e);
        e->H = T;
        e->w = 0.f;
        e->valid = true;
    } else {
        double d = now - e->prevTime;
        dt = (d > 0.0 && d < 0.25) ? static_cast<float>(d) : 0.f;
        float dx = x - e->prevX, dy = y - e->prevY;
        ds = sqrtf(dx * dx + dy * dy);
        dz = T - e->prevT;
        if (ds > cfg.snapDistance || fabsf(dz) > cfg.snapDistance) {
            ResetSlope(e);
            e->H = T;
            e->w = 0.f;
            ds = dz = 0.f;
        } else if (ds > 0.001f) {
            UpdateSlope(e, cfg, ds, dz);
        }
    }
    e->prevTime = now;
    e->prevX = x, e->prevY = y, e->prevT = T;

    // ease the window slope in by distance: a step entering the window must not move the body
    if (cfg.slopeSmooth > 0.f) e->ss += (e->slope - e->ss) * Sat(ds / cfg.slopeSmooth);
    else e->ss = e->slope;

    // ramp follower (always maintained, so it is ready when the blend weight rises)
    e->H += e->ss * ds;
    float a = 1.f - (1.f - Sat(ds / cfg.followDistance)) * (1.f - Sat(dt / cfg.settleTime));
    e->H += (T - e->H) * a;
    e->H = Clamp(e->H, T - cfg.limit, T + cfg.limit);
    float radius = *reinterpret_cast<const float*>(actor + kCollisionRadius);
    if (!_finite(radius) || radius < 0.f || radius > 200.f) radius = 0.f;
    float as = fabsf(e->ss);
    float rampOff = Clamp(e->H - cfg.footBias * as * radius - T, -cfg.limit, cfg.limit);

    // blend weight from the slope, rate limited
    float wt = Sat((as - cfg.flatSlope) / (cfg.stairSlope - cfg.flatSlope));
    wt = wt * wt * (3.f - 2.f * wt);
    float step = cfg.blendSpeed * dt;
    if (e->w < wt) e->w = e->w + step > wt ? wt : e->w + step;
    else if (e->w > wt) e->w = e->w - step < wt ? wt : e->w - step;

    float outOff = gameOff + (rampOff - gameOff) * e->w;
    if (e->w > 0.f) *rootZ = preZ + outOff;

    // crouch floor-foot IK off while on stairs
    if (!cfg.crouchFeetIKOnStairs) SetFeetIK(e, model, e->w >= 0.5f || (e->feetIKOff && wt > 0.f));
    else SetFeetIK(e, model, false);

    if (cfg.debug && player && g_log) {
        float vis = T + outOff;
        if (e->visValid) {
            float j = fabsf(vis - e->prevVis);
            if (j > e->wJump) e->wJump = j;
        }
        e->prevVis = vis;
        e->visValid = true;
        if (e->wFrames == 0) {
            e->wGameLo = e->wGameHi = gameOff;
            e->wOutLo = e->wOutHi = outOff;
            e->wSlopeMin = e->wSlopeMax = e->ss;
        }
        e->wGameLo = gameOff < e->wGameLo ? gameOff : e->wGameLo;
        e->wGameHi = gameOff > e->wGameHi ? gameOff : e->wGameHi;
        e->wOutLo = outOff < e->wOutLo ? outOff : e->wOutLo;
        e->wOutHi = outOff > e->wOutHi ? outOff : e->wOutHi;
        e->wSlopeMin = e->ss < e->wSlopeMin ? e->ss : e->wSlopeMin;
        e->wSlopeMax = e->ss > e->wSlopeMax ? e->ss : e->wSlopeMax;
        if (e->w > e->wWMax) e->wWMax = e->w;
        if (infl > 0) ++e->wInfl;
        if (e->feetIKOff) ++e->wIKOff;
        ++e->wFrames;
        e->wTime += dt;
        if (e->wTime >= 1.f) {
            if (e->wWMax > 0.f || e->wSlopeMax - e->wSlopeMin > 0.05f || fabsf(e->wSlopeMax) > 0.05f)
                Log("pawn %p r=%.0f h=%.0f slope %+.2f..%+.2f blend<=%.2f | %d updates, root-influence %d, "
                    "feetIK off %d | game offset %+.1f..%+.1f -> shown %+.1f..%+.1f | biggest frame jump %.1f",
                    actor, radius, *reinterpret_cast<const float*>(actor + kCollisionHeight), e->wSlopeMin,
                    e->wSlopeMax, e->wWMax, e->wFrames, e->wInfl, e->wIKOff, e->wGameLo, e->wGameHi, e->wOutLo,
                    e->wOutHi, e->wJump);
            e->wTime = e->wJump = e->wWMax = 0.f;
            e->wInfl = e->wFrames = e->wIKOff = 0;
        }
    }
    ReleaseSRWLockExclusive(&g_lock);
}

// ---------------------------------------------------------------------------------------------
// Install
// ---------------------------------------------------------------------------------------------
DWORD CallTarget(DWORD site) { return site + 5 + *reinterpret_cast<const int*>(site + 1); }

// memcmp that counts a fault while reading as a mismatch.
bool SameBytes(DWORD va, const BYTE* bytes, size_t n) {
    __try {
        return memcmp(reinterpret_cast<const void*>(va), bytes, n) == 0;
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return false;
    }
}

const DWORD G_NetSession = scc::VA(0x0142DFC4, 0x0142F084);  // != 0: networked lockstep session

bool Networked() {
    __try {
        return *reinterpret_cast<volatile DWORD*>(G_NetSession) != 0;
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return false;
    }
}

bool Install() {
    int build = scc::GameBuild();
    Log("Game build: %s", scc::BuildName(build));
    if (build == scc::BUILD_UNKNOWN) {
        Log("Not available on this build; nothing patched");
        return false;
    }
    if (!SameBytes(kUpdateFn, kUpdateFnBytes, sizeof(kUpdateFnBytes))) {
        Log("Unexpected bytes at 0x%lX; nothing patched", kUpdateFn);
        return false;
    }
    if (!SameBytes(kUpdateSite - (sizeof(kUpdateSiteBytes) - 1), kUpdateSiteBytes, sizeof(kUpdateSiteBytes))) {
        Log("Unexpected bytes before call 0x%lX; nothing patched", kUpdateSite);
        return false;
    }
    DWORD mine = reinterpret_cast<DWORD>(&WrapUpdate), cur = CallTarget(kUpdateSite);
    if (cur == mine) return true;
    if (cur != kUpdateFn) {
        Log("Call at 0x%lX goes to 0x%lX (another mod?), expected 0x%lX; nothing patched", kUpdateSite, cur,
            kUpdateFn);
        return false;
    }
    BYTE* p = reinterpret_cast<BYTE*>(kUpdateSite);
    DWORD old;
    if (!VirtualProtect(p, 5, PAGE_EXECUTE_READWRITE, &old)) {
        Log("VirtualProtect failed at 0x%lX", kUpdateSite);
        return false;
    }
    *reinterpret_cast<int*>(p + 1) = static_cast<int>(mine - (kUpdateSite + 5));
    VirtualProtect(p, 5, old, &old);
    FlushInstructionCache(GetCurrentProcess(), p, 5);
    Log("Hooked anim height update call at 0x%lX (CSCAnimModel 0x%lX)", kUpdateSite, kUpdateFn);
    return true;
}

// Reads the INI and stores its time, so the Worker doesn't load the same edit again. The whole read
// is under g_loadLock: a Worker read that started before a ConvictionReload can't store older values
// after it. onlyIfChanged: skip when the file time is the one already loaded.
void Reload(bool onlyIfChanged) {
    AcquireSRWLockExclusive(&g_loadLock);
    FILETIME t;
    bool have = IniTime(&t);
    if (!onlyIfChanged || (have && CompareFileTime(&t, &g_iniTime) != 0)) {
        if (have) g_iniTime = t;
        if (!onlyIfChanged) Log("Settings reloaded (Conviction.Sync):");
        LoadSettings(true);
    }
    ReleaseSRWLockExclusive(&g_loadLock);
}

DWORD WINAPI Worker(LPVOID) {
    bool live = GetPrivateProfileIntA("MAIN", "LiveReload", 1, g_ini) != 0;
    while (live) {
        Sleep(500);
        // In a networked session only Conviction.Sync may change settings (both PCs at the same time).
        if (!Networked()) Reload(true);
    }
    return 0;
}

}  // namespace

// Re-reads this mod's INI and applies every setting that can change while the game runs.
// Called by Conviction.Sync on the game thread, outside a running co-op match. Returns 1.
extern "C" __declspec(dllexport) int __cdecl ConvictionReload() {
    Reload(false);
    return 1;
}

BOOL APIENTRY DllMain(HMODULE module, DWORD reason, LPVOID) {
    if (reason != DLL_PROCESS_ATTACH) return TRUE;
    DisableThreadLibraryCalls(module);
    if (!IsGameProcess()) return TRUE;
    GetModuleFileNameA(module, g_dir, MAX_PATH);
    if (char* slash = strrchr(g_dir, '\\')) *slash = '\0';
    snprintf(g_ini, sizeof(g_ini), "%s\\ConvictionStairs.ini", g_dir);
    if (GetPrivateProfileIntA("MAIN", "Log", 1, g_ini) != 0) {
        char path[MAX_PATH];
        snprintf(path, sizeof(path), "%s\\.log", g_dir);  // logs go in scripts\.log
        CreateDirectoryA(path, nullptr);
        snprintf(path, sizeof(path), "%s\\.log\\ConvictionStairs.log", g_dir);
        g_log = _fsopen(path, "w", _SH_DENYWR);
    }
    Log("ConvictionStairs v3 loaded");
    IniTime(&g_iniTime);
    LoadSettings(true);
    if (Install()) {
        if (HANDLE h = CreateThread(nullptr, 0, Worker, nullptr, 0, nullptr)) CloseHandle(h);
    }
    return TRUE;
}
