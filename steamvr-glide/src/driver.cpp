// SteamVR "glide" driver v2: moves the whole playspace with the right thumbstick.
// Hooks IVRServerDriverHost::TrackedDevicePoseUpdated (adds an offset to every device) and
// IVRDriverInput (reads the stick). v2 adds diagnostics: writes %USERPROFILE%\glide_log.txt.
#define NOMINMAX
#define _CRT_SECURE_NO_WARNINGS
#include <windows.h>
#include <openvr_driver.h>
#include "MinHook.h"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

using namespace vr;

namespace {

struct Comp { PropertyContainerHandle_t container; int axis; float value; int hand; };

std::mutex g_mu;
std::unordered_map<VRInputComponentHandle_t, Comp> g_comps;

std::atomic<float> g_speed{2.0f};
float g_step = 0.25f, g_deadzone = 0.2f;
bool g_strafe = true, g_swallow = false;
int g_targetRole = TrackedControllerRole_RightHand;   // 0 = any hand

std::atomic<float> g_fx{0.f}, g_fz{-1.f};
std::atomic<double> g_offX{0.0}, g_offY{0.0}, g_offZ{0.0};
std::atomic<bool> g_run{false};
std::thread g_thread;

std::atomic<unsigned long long> g_poseCalls{0}, g_sizeMismatch{0}, g_updCalls{0}, g_updUnknown{0};
std::atomic<unsigned long long> g_seenIds{0};

bool MatchesHand(int hand) { return g_targetRole == 0 || hand == g_targetRole; }

using PoseFn = void (*)(void*, uint32_t, const DriverPose_t&, uint32_t);
using CreateScalarFn = EVRInputError (*)(void*, PropertyContainerHandle_t, const char*,
                                         VRInputComponentHandle_t*, EVRScalarType, EVRScalarUnits);
using UpdateScalarFn = EVRInputError (*)(void*, VRInputComponentHandle_t, float, double);
PoseFn g_origPose = nullptr;
CreateScalarFn g_origCreate = nullptr;
UpdateScalarFn g_origUpdate = nullptr;

std::mutex g_logMu;
FILE* g_logFile = nullptr;

void Logf(const char* fmt, ...) {
  char buf[640];
  va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof(buf), fmt, ap); va_end(ap);
  std::lock_guard<std::mutex> lk(g_logMu);
  if (g_logFile) { std::fprintf(g_logFile, "%s\n", buf); std::fflush(g_logFile); }
  if (VRDriverLog()) { VRDriverLog()->Log("[glide] "); VRDriverLog()->Log(buf); VRDriverLog()->Log("\n"); }
}

HmdQuaternion_t Mul(const HmdQuaternion_t& a, const HmdQuaternion_t& b) {
  HmdQuaternion_t r;
  r.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
  r.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
  r.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
  r.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
  return r;
}

void Detour_Pose(void* self, uint32_t id, const DriverPose_t& pose, uint32_t size) {
  g_poseCalls++;
  if (id < 64) {
    unsigned long long bit = 1ULL << id;
    if (!(g_seenIds.fetch_or(bit) & bit)) Logf("first pose update for device id %u (pose struct size %u, ours %u)", id, size, (unsigned)sizeof(DriverPose_t));
  }
  if (size != sizeof(DriverPose_t)) { g_sizeMismatch++; g_origPose(self, id, pose, size); return; }
  DriverPose_t p = pose;
  if (id == k_unTrackedDeviceIndex_Hmd && pose.poseIsValid) {
    HmdQuaternion_t q = Mul(pose.qWorldFromDriverRotation, pose.qRotation);
    float fx = -2.f * (q.x * q.z + q.w * q.y);
    float fz = -(1.f - 2.f * (q.x * q.x + q.y * q.y));
    float len = std::sqrt(fx * fx + fz * fz);
    if (len > 0.2f) { g_fx = fx / len; g_fz = fz / len; }
  }
  p.vecWorldFromDriverTranslation[0] += g_offX;
  p.vecWorldFromDriverTranslation[1] += g_offY;
  p.vecWorldFromDriverTranslation[2] += g_offZ;
  g_origPose(self, id, p, size);
}

EVRInputError Detour_CreateScalar(void* self, PropertyContainerHandle_t c, const char* name,
                                  VRInputComponentHandle_t* h, EVRScalarType t, EVRScalarUnits u) {
  EVRInputError e = g_origCreate(self, c, name, h, t, u);
  if (e == VRInputError_None && name && h) {
    int axis = -1;
    if (!std::strcmp(name, "/input/joystick/x") || !std::strcmp(name, "/input/thumbstick/x")) axis = 0;
    if (!std::strcmp(name, "/input/joystick/y") || !std::strcmp(name, "/input/thumbstick/y")) axis = 1;
    if (axis >= 0) {
      std::lock_guard<std::mutex> lk(g_mu);
      g_comps[*h] = Comp{c, axis, 0.f, -1};
    }
    Logf("scalar component created: '%s' container=%llu handle=%llu %s", name,
         (unsigned long long)c, (unsigned long long)*h, axis >= 0 ? "(TRACKED)" : "");
  }
  return e;
}

EVRInputError Detour_UpdateScalar(void* self, VRInputComponentHandle_t h, float v, double t) {
  g_updCalls++;
  bool swallow = false;
  {
    std::lock_guard<std::mutex> lk(g_mu);
    auto it = g_comps.find(h);
    if (it != g_comps.end()) {
      it->second.value = v;
      swallow = g_swallow && MatchesHand(it->second.hand);
    } else {
      g_updUnknown++;
    }
  }
  return g_origUpdate(self, h, swallow ? 0.f : v, t);
}

std::string GetStr(PropertyContainerHandle_t c, ETrackedDeviceProperty p) {
  char buf[256] = {};
  PropertyRead_t r = {};
  r.prop = p; r.pvBuffer = buf; r.unBufferSize = sizeof(buf); r.unTag = k_unStringPropertyTag;
  VRPropertiesRaw()->ReadPropertyBatch(c, &r, 1);
  return r.eError == TrackedProp_Success ? std::string(buf) : std::string();
}

// Returns 1 (left), 2 (right) or -1 (unknown). Also fills a description for the log.
int ProbeHand(PropertyContainerHandle_t c, std::string& desc) {
  ETrackedPropertyError err = TrackedProp_Success;
  int32_t role = VRProperties()->GetInt32Property(c, Prop_ControllerRoleHint_Int32, &err);
  std::string model = GetStr(c, Prop_ModelNumber_String);
  std::string render = GetStr(c, Prop_RenderModelName_String);
  std::string ctype = GetStr(c, Prop_ControllerType_String);
  char tmp[512];
  std::snprintf(tmp, sizeof(tmp), "role=%d err=%d model='%s' render='%s' type='%s'",
                (int)role, (int)err, model.c_str(), render.c_str(), ctype.c_str());
  desc = tmp;
  if (err == TrackedProp_Success && (role == 1 || role == 2)) return role;
  std::string s = model + " " + render;
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char ch) { return (char)std::tolower(ch); });
  if (s.find("right") != std::string::npos) return 2;
  if (s.find("left") != std::string::npos) return 1;
  return -1;
}

bool Down(int vk) { return (GetAsyncKeyState(vk) & 0x8000) != 0; }

void Worker() {
  timeBeginPeriod(1);
  LARGE_INTEGER freq, last, now;
  QueryPerformanceFrequency(&freq);
  QueryPerformanceCounter(&last);
  ULONGLONG lastRole = 0, lastStatus = GetTickCount64();
  bool pUp = false, pDown = false, pReset = false;

  while (g_run) {
    Sleep(2);
    QueryPerformanceCounter(&now);
    double dt = double(now.QuadPart - last.QuadPart) / double(freq.QuadPart);
    last = now;
    if (dt > 0.1) dt = 0.1;

    // Work out which hand each stick component belongs to.
    if (GetTickCount64() - lastRole > 500) {
      lastRole = GetTickCount64();
      std::vector<std::pair<VRInputComponentHandle_t, PropertyContainerHandle_t>> todo;
      { std::lock_guard<std::mutex> lk(g_mu);
        for (auto& kv : g_comps) if (kv.second.hand < 0) todo.push_back({kv.first, kv.second.container}); }
      for (auto& t : todo) {
        std::string desc;
        int hand = ProbeHand(t.second, desc);
        if (hand > 0) {
          { std::lock_guard<std::mutex> lk(g_mu);
            auto it = g_comps.find(t.first);
            if (it != g_comps.end()) it->second.hand = hand; }
          Logf("handle %llu resolved to hand %d (%s)", (unsigned long long)t.first, hand, desc.c_str());
        }
      }
    }

    // Hotkeys: Ctrl+Alt+Up/Down = speed, Ctrl+Alt+Backspace = reset position offset.
    bool mod = Down(VK_CONTROL) && Down(VK_MENU);
    bool up = mod && Down(VK_UP), dn = mod && Down(VK_DOWN), rs = mod && Down(VK_BACK);
    if (up && !pUp) { g_speed = std::fmin(20.f, g_speed + g_step); Logf("speed = %.2f", (double)g_speed); }
    if (dn && !pDown) { g_speed = std::fmax(0.25f, g_speed - g_step); Logf("speed = %.2f", (double)g_speed); }
    if (rs && !pReset) { g_offX = 0; g_offY = 0; g_offZ = 0; Logf("offset reset"); }
    pUp = up; pDown = dn; pReset = rs;

    // Read stick for the target hand.
    float sx = 0.f, sy = 0.f;
    size_t total = 0, matched = 0;
    { std::lock_guard<std::mutex> lk(g_mu);
      total = g_comps.size();
      for (auto& kv : g_comps) {
        const Comp& c = kv.second;
        if (!MatchesHand(c.hand)) continue;
        matched++;
        float& dst = c.axis == 0 ? sx : sy;
        if (std::fabs(c.value) > std::fabs(dst)) dst = c.value;
      } }

    if (GetTickCount64() - lastStatus > 5000) {
      lastStatus = GetTickCount64();
      Logf("status: poseCalls=%llu sizeMismatch=%llu scalarUpdates=%llu unknownHandleUpdates=%llu "
           "stickComps=%zu matchedHand=%zu stick=(%.2f,%.2f) speed=%.2f offset=(%.2f,%.2f)",
           g_poseCalls.load(), g_sizeMismatch.load(), g_updCalls.load(), g_updUnknown.load(),
           total, matched, sx, sy, (double)g_speed, g_offX.load(), g_offZ.load());
    }

    if (!g_strafe) sx = 0.f;
    float mag = std::sqrt(sx * sx + sy * sy);
    if (mag <= g_deadzone) continue;
    float scale = std::fmin(1.f, (mag - g_deadzone) / (1.f - g_deadzone));
    sx = sx / mag * scale; sy = sy / mag * scale;

    float fx = g_fx, fz = g_fz;
    float rx = -fz, rz = fx;                 // right = forward rotated 90 degrees
    double vx = (fx * sy + rx * sx) * g_speed;
    double vz = (fz * sy + rz * sx) * g_speed;
    g_offX = g_offX + vx * dt;
    g_offZ = g_offZ + vz * dt;
  }
  timeEndPeriod(1);
}

class Provider : public IServerTrackedDeviceProvider {
 public:
  EVRInitError Init(IVRDriverContext* ctx) override {
    VR_INIT_SERVER_DRIVER_CONTEXT(ctx);

    if (const char* up = std::getenv("USERPROFILE")) {
      std::string path = std::string(up) + "\\glide_log.txt";
      g_logFile = std::fopen(path.c_str(), "w");
    }
    Logf("glide v2 starting");

    auto* s = VRSettings();
    float sp = s->GetFloat("driver_glide", "speed");
    g_speed = sp > 0.f ? sp : 2.0f;
    float st = s->GetFloat("driver_glide", "speed_step");
    if (st > 0.f) g_step = st;
    g_deadzone = std::fmin(0.9f, std::fmax(0.f, s->GetFloat("driver_glide", "deadzone")));
    g_strafe = s->GetBool("driver_glide", "strafe");
    g_swallow = s->GetBool("driver_glide", "swallow_stick");
    char hand[16] = {};
    s->GetString("driver_glide", "hand", hand, sizeof(hand));
    if (!std::strcmp(hand, "left")) g_targetRole = TrackedControllerRole_LeftHand;
    else if (!std::strcmp(hand, "any")) g_targetRole = 0;
    else g_targetRole = TrackedControllerRole_RightHand;
    Logf("settings: speed=%.2f deadzone=%.2f hand='%s' strafe=%d swallow=%d", (double)g_speed,
         (double)g_deadzone, hand, (int)g_strafe, (int)g_swallow);

    if (MH_Initialize() != MH_OK) { Logf("MH_Initialize failed"); return VRInitError_None; }
    // vtable slots: IVRServerDriverHost[1]=TrackedDevicePoseUpdated,
    // IVRDriverInput[2]=CreateScalarComponent, [3]=UpdateScalarComponent.
    void** host = *reinterpret_cast<void***>(VRServerDriverHost());
    void** input = *reinterpret_cast<void***>(VRDriverInput());
    MH_STATUS a = MH_CreateHook(host[1], (LPVOID)&Detour_Pose, (LPVOID*)&g_origPose);
    MH_STATUS b = MH_CreateHook(input[2], (LPVOID)&Detour_CreateScalar, (LPVOID*)&g_origCreate);
    MH_STATUS c = MH_CreateHook(input[3], (LPVOID)&Detour_UpdateScalar, (LPVOID*)&g_origUpdate);
    MH_STATUS d = (a == MH_OK && b == MH_OK && c == MH_OK) ? MH_EnableHook(MH_ALL_HOOKS) : MH_ERROR_NOT_INITIALIZED;
    Logf("hook results: pose=%d create=%d update=%d enable=%d (0 = OK)", (int)a, (int)b, (int)c, (int)d);
    if (d == MH_OK) { Logf("hooks installed"); g_run = true; g_thread = std::thread(Worker); }
    else Logf("hook install FAILED");
    return VRInitError_None;
  }
  void Cleanup() override {
    g_run = false;
    if (g_thread.joinable()) g_thread.join();
    MH_DisableHook(MH_ALL_HOOKS);
    Sleep(50);
    MH_Uninitialize();
    if (g_logFile) { std::fclose(g_logFile); g_logFile = nullptr; }
  }
  const char* const* GetInterfaceVersions() override { return k_InterfaceVersions; }
  void RunFrame() override {}
  bool ShouldBlockStandbyMode() override { return false; }
  void EnterStandby() override {}
  void LeaveStandby() override {}
};

Provider g_provider;

}  // namespace

extern "C" __declspec(dllexport) void* HmdDriverFactory(const char* name, int* rc) {
  if (!std::strcmp(name, IServerTrackedDeviceProvider_Version)) return &g_provider;
  if (rc) *rc = VRInitError_Init_InterfaceNotFound;
  return nullptr;
}
