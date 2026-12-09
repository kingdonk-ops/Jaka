// Quest 3 native OpenXR app: shows a realistic JAKA Zu 7 and drives the real one over Wi-Fi.
//
// Right controller:  trigger (hold) = deadman: the robot only moves while it is held
//                    B = switch mode: MIRROR -> GRAB -> JOINT
//                    A = place the robot base here (point the controller along robot +X)
//   MIRROR: the robot copies your hand's movement while the trigger is held
//   GRAB:   squeeze grip on the robot's head and drag it; hold the trigger and the arm follows
//           thumbstick click = put the target back on the robot
//   JOINT:  thumbstick left/right = choose a joint, thumbstick up/down (+ trigger) = turn it
// Left controller:   X = E-STOP     hold Y for 2 s = reset / reconnect     Menu = setup panel
#define XR_USE_PLATFORM_ANDROID
#define XR_USE_GRAPHICS_API_OPENGL_ES
#include <EGL/egl.h>
#include <GLES3/gl3.h>
#include <android/log.h>
#include <android_native_app_glue.h>
#include <jni.h>
#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>
#include <sys/stat.h>

#include <array>
#include <cstdio>
#include <fstream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include "anchor.hpp"
#include "gfx.hpp"
#include "robot.hpp"
#include "zu7_model.hpp"

using namespace tk;

#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, "questjaka", __VA_ARGS__)

namespace {

std::string g_dir;  // app files dir on the headset
std::mutex g_log_mtx;

void log_line(const std::string& s) {
    std::lock_guard<std::mutex> g(g_log_mtx);
    LOGI("%s", s.c_str());
    std::ofstream f(g_dir + "/log.txt", std::ios::app);
    f << s << "\n";
}

#define XR(call)                                                                  \
    do {                                                                          \
        XrResult r_ = (call);                                                     \
        if (XR_FAILED(r_)) { log_line(std::string("FATAL ") + #call + " = " + std::to_string(r_)); return false; } \
    } while (0)

std::string read_file(const std::string& p) {
    std::ifstream f(p);
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

void mkdirs(const std::string& p) {
    for (size_t i = 1; i <= p.size(); i++)
        if (i == p.size() || p[i] == '/') mkdir(p.substr(0, i).c_str(), 0770);
}

M3 quat_to_M3(const XrQuaternionf& q) {
    double x = q.x, y = q.y, z = q.z, w = q.w;
    M3 R;
    double r[3][3] = {{1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)},
                      {2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)},
                      {2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)}};
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) R.m[i][j] = r[i][j];
    return R;
}
V3 v3(const XrVector3f& v) { return {v.x, v.y, v.z}; }

void load_anchor(Anchor& a) {
    std::istringstream in(read_file(g_dir + "/anchor.txt"));
    V3 p;
    double y;
    if (in >> p.x >> p.y >> p.z >> y) { a.pos = p; a.yaw = y; }
}
void save_anchor(const Anchor& a) {
    std::ofstream f(g_dir + "/anchor.txt");
    f << a.pos.x << " " << a.pos.y << " " << a.pos.z << " " << a.yaw << "\n";
}

struct Button { XrAction a = XR_NULL_HANDLE; bool down = false, pressed = false; };

// A thumbstick axis turned into discrete steps: one step on push, then auto-repeat while held.
struct StickStep {
    int dir = 0;
    double next = 0;
    int update(float v, double now) {
        int d = v > 0.7f ? 1 : v < -0.7f ? -1 : 0;
        if (d == 0) { dir = 0; return 0; }
        if (d != dir) { dir = d; next = now + 0.45; return d; }
        if (now >= next) { next = now + 0.12; return d; }
        return 0;
    }
};

enum class UiMode { Mirror, Grab, Joint };
const char* mode_name(UiMode m) { return m == UiMode::Mirror ? "MIRROR" : m == UiMode::Grab ? "GRAB" : "JOINT"; }

struct ArmMeshes {
    std::array<std::array<gx::Mesh, zu7::kFinishes>, 7> part;
    std::array<gx::Mesh, 6> ring;
    std::array<std::array<gx::Mesh, 3>, 7> stl;  // CAD meshes per finish (Red, Silver, Cap), used instead of the built-in shapes
    std::array<bool, 7> has_stl{};
    DHTable built_for{};
};

struct App {
    android_app* android = nullptr;
    bool resumed = false;

    XrInstance instance = XR_NULL_HANDLE;
    XrSystemId system = XR_NULL_SYSTEM_ID;
    XrSession session = XR_NULL_HANDLE;
    XrSpace space = XR_NULL_HANDLE;
    XrSessionState state = XR_SESSION_STATE_UNKNOWN;
    bool running = false, exit = false;

    EGLDisplay egl_display = EGL_NO_DISPLAY;
    EGLConfig egl_config = nullptr;
    EGLContext egl_context = EGL_NO_CONTEXT;
    EGLSurface egl_surface = EGL_NO_SURFACE;

    struct Eye {
        XrSwapchain swapchain = XR_NULL_HANDLE;
        int32_t w = 0, h = 0;
        std::vector<XrSwapchainImageOpenGLESKHR> images;
        GLuint depth = 0;
    };
    std::array<Eye, 2> eyes;
    GLuint fbo = 0;
    bool srgb = false;

    bool has_passthrough_ext = false;
    XrPassthroughFB passthrough = XR_NULL_HANDLE;
    XrPassthroughLayerFB pt_layer = XR_NULL_HANDLE;

    XrActionSet action_set = XR_NULL_HANDLE;
    XrAction trigger = XR_NULL_HANDLE, squeeze = XR_NULL_HANDLE, grip_pose = XR_NULL_HANDLE, aim_pose = XR_NULL_HANDLE,
             haptic = XR_NULL_HANDLE, stick = XR_NULL_HANDLE;
    Button btn_a, btn_b, btn_x, btn_y, btn_stick, btn_menu, btn_lstick;
    XrPath hand_path[2]{};  // 0 = left, 1 = right
    XrSpace grip_space[2]{XR_NULL_HANDLE, XR_NULL_HANDLE};
    XrSpace aim_space = XR_NULL_HANDLE;

    // app state
    Config cfg;
    std::unique_ptr<Controller> ctl;
    std::unique_ptr<Limiter> preview;  // only for its workspace clamp
    Anchor anchor;
    UiMode mode = UiMode::Mirror;
    V3 target_p{0, 1, -0.6};  // GRAB target, world
    M3 target_R;
    bool grabbed = false, near_head = false;
    V3 grab_off_p;
    M3 grab_off_R;
    int sel_joint = 1;
    StickStep joint_step;
    Joints ghost_q{};
    bool show_ghost = false;
    double y_held_since = -1, next_haptic = 0;
    Controller::State st;

    // setup panel (left Menu button)
    bool panel = false;
    int panel_row = 0;
    bool p_sim = true;
    int p_ip[4] = {10, 5, 5, 100};
    int p_speed = 150;
    StickStep panel_rows, panel_vals;

    gx::Shader shader;
    gx::Mesh cube, cyl, sphere, text;
    ArmMeshes arm;
    gx::Mat4 text_model{};
    bool text_model_valid = false;
    size_t text_lines = 0;
    std::string hud_text;
};

// ---------------- setup ----------------

bool init_loader(App& a) {
    PFN_xrInitializeLoaderKHR init = nullptr;
    XR(xrGetInstanceProcAddr(XR_NULL_HANDLE, "xrInitializeLoaderKHR", reinterpret_cast<PFN_xrVoidFunction*>(&init)));
    XrLoaderInitInfoAndroidKHR li{XR_TYPE_LOADER_INIT_INFO_ANDROID_KHR};
    li.applicationVM = a.android->activity->vm;
    li.applicationContext = a.android->activity->clazz;
    XR(init(reinterpret_cast<const XrLoaderInitInfoBaseHeaderKHR*>(&li)));
    return true;
}

bool create_instance(App& a) {
    uint32_t n = 0;
    XR(xrEnumerateInstanceExtensionProperties(nullptr, 0, &n, nullptr));
    std::vector<XrExtensionProperties> props(n, {XR_TYPE_EXTENSION_PROPERTIES});
    XR(xrEnumerateInstanceExtensionProperties(nullptr, n, &n, props.data()));
    for (auto& p : props) if (!std::strcmp(p.extensionName, XR_FB_PASSTHROUGH_EXTENSION_NAME)) a.has_passthrough_ext = true;

    std::vector<const char*> exts = {XR_KHR_ANDROID_CREATE_INSTANCE_EXTENSION_NAME, XR_KHR_OPENGL_ES_ENABLE_EXTENSION_NAME};
    if (a.has_passthrough_ext && a.cfg.passthrough) exts.push_back(XR_FB_PASSTHROUGH_EXTENSION_NAME);

    XrInstanceCreateInfoAndroidKHR ai{XR_TYPE_INSTANCE_CREATE_INFO_ANDROID_KHR};
    ai.applicationVM = a.android->activity->vm;
    ai.applicationActivity = a.android->activity->clazz;
    XrInstanceCreateInfo ci{XR_TYPE_INSTANCE_CREATE_INFO};
    ci.next = &ai;
    std::strcpy(ci.applicationInfo.applicationName, "JAKA Teleop");
    ci.applicationInfo.applicationVersion = 1;
    std::strcpy(ci.applicationInfo.engineName, "none");
    ci.applicationInfo.apiVersion = XR_MAKE_VERSION(1, 0, 0);
    ci.enabledExtensionCount = static_cast<uint32_t>(exts.size());
    ci.enabledExtensionNames = exts.data();
    XR(xrCreateInstance(&ci, &a.instance));

    XrSystemGetInfo si{XR_TYPE_SYSTEM_GET_INFO};
    si.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
    XR(xrGetSystem(a.instance, &si, &a.system));
    return true;
}

bool init_egl(App& a) {
    PFN_xrGetOpenGLESGraphicsRequirementsKHR get_req = nullptr;
    XR(xrGetInstanceProcAddr(a.instance, "xrGetOpenGLESGraphicsRequirementsKHR", reinterpret_cast<PFN_xrVoidFunction*>(&get_req)));
    XrGraphicsRequirementsOpenGLESKHR req{XR_TYPE_GRAPHICS_REQUIREMENTS_OPENGL_ES_KHR};
    XR(get_req(a.instance, a.system, &req));  // required before session creation

    a.egl_display = eglGetDisplay(EGL_DEFAULT_DISPLAY);
    eglInitialize(a.egl_display, nullptr, nullptr);
    const EGLint EGL_OPENGL_ES3_BIT_ = 0x40;
    EGLint attr[] = {EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_ALPHA_SIZE, 8,
                     EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT_, EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_NONE};
    EGLint count = 0;
    if (!eglChooseConfig(a.egl_display, attr, &a.egl_config, 1, &count) || count == 0) { log_line("FATAL no EGL config"); return false; }
    EGLint ctx_attr[] = {EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE};
    a.egl_context = eglCreateContext(a.egl_display, a.egl_config, EGL_NO_CONTEXT, ctx_attr);
    EGLint pb[] = {EGL_WIDTH, 16, EGL_HEIGHT, 16, EGL_NONE};
    a.egl_surface = eglCreatePbufferSurface(a.egl_display, a.egl_config, pb);
    if (a.egl_context == EGL_NO_CONTEXT || !eglMakeCurrent(a.egl_display, a.egl_surface, a.egl_surface, a.egl_context)) {
        log_line("FATAL EGL context");
        return false;
    }
    return true;
}

bool create_session(App& a) {
    XrGraphicsBindingOpenGLESAndroidKHR gb{XR_TYPE_GRAPHICS_BINDING_OPENGL_ES_ANDROID_KHR};
    gb.display = a.egl_display;
    gb.config = a.egl_config;
    gb.context = a.egl_context;
    XrSessionCreateInfo sci{XR_TYPE_SESSION_CREATE_INFO};
    sci.next = &gb;
    sci.systemId = a.system;
    XR(xrCreateSession(a.instance, &sci, &a.session));

    XrReferenceSpaceCreateInfo rs{XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
    rs.poseInReferenceSpace.orientation.w = 1;
    rs.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_STAGE;  // floor level, stays put between sessions
    if (XR_FAILED(xrCreateReferenceSpace(a.session, &rs, &a.space))) {
        log_line("no STAGE space, using LOCAL (robot placement won't be at floor height)");
        rs.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_LOCAL;
        XR(xrCreateReferenceSpace(a.session, &rs, &a.space));
    }
    return true;
}

bool create_swapchains(App& a) {
    uint32_t n = 0;
    XR(xrEnumerateViewConfigurationViews(a.instance, a.system, XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO, 0, &n, nullptr));
    std::vector<XrViewConfigurationView> views(n, {XR_TYPE_VIEW_CONFIGURATION_VIEW});
    XR(xrEnumerateViewConfigurationViews(a.instance, a.system, XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO, n, &n, views.data()));
    if (n != 2) { log_line("FATAL expected 2 views"); return false; }

    XR(xrEnumerateSwapchainFormats(a.session, 0, &n, nullptr));
    std::vector<int64_t> fmts(n);
    XR(xrEnumerateSwapchainFormats(a.session, n, &n, fmts.data()));
    int64_t fmt = GL_RGBA8;
    for (int64_t f : fmts) if (f == GL_SRGB8_ALPHA8) { fmt = f; a.srgb = true; }

    for (int i = 0; i < 2; i++) {
        auto& e = a.eyes[i];
        e.w = static_cast<int32_t>(views[i].recommendedImageRectWidth);
        e.h = static_cast<int32_t>(views[i].recommendedImageRectHeight);
        XrSwapchainCreateInfo sc{XR_TYPE_SWAPCHAIN_CREATE_INFO};
        sc.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT | XR_SWAPCHAIN_USAGE_SAMPLED_BIT;
        sc.format = fmt;
        sc.sampleCount = 1;
        sc.width = static_cast<uint32_t>(e.w);
        sc.height = static_cast<uint32_t>(e.h);
        sc.faceCount = 1;
        sc.arraySize = 1;
        sc.mipCount = 1;
        XR(xrCreateSwapchain(a.session, &sc, &e.swapchain));
        XR(xrEnumerateSwapchainImages(e.swapchain, 0, &n, nullptr));
        e.images.assign(n, {XR_TYPE_SWAPCHAIN_IMAGE_OPENGL_ES_KHR});
        XR(xrEnumerateSwapchainImages(e.swapchain, n, &n, reinterpret_cast<XrSwapchainImageBaseHeader*>(e.images.data())));
        glGenRenderbuffers(1, &e.depth);
        glBindRenderbuffer(GL_RENDERBUFFER, e.depth);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, e.w, e.h);
    }
    glGenFramebuffers(1, &a.fbo);
    return true;
}

void create_passthrough(App& a) {
    if (!a.has_passthrough_ext || !a.cfg.passthrough) return;
    PFN_xrCreatePassthroughFB create_pt = nullptr;
    PFN_xrCreatePassthroughLayerFB create_layer = nullptr;
    xrGetInstanceProcAddr(a.instance, "xrCreatePassthroughFB", reinterpret_cast<PFN_xrVoidFunction*>(&create_pt));
    xrGetInstanceProcAddr(a.instance, "xrCreatePassthroughLayerFB", reinterpret_cast<PFN_xrVoidFunction*>(&create_layer));
    if (!create_pt || !create_layer) return;
    XrPassthroughCreateInfoFB pci{XR_TYPE_PASSTHROUGH_CREATE_INFO_FB};
    pci.flags = XR_PASSTHROUGH_IS_RUNNING_AT_CREATION_BIT_FB;
    if (XR_FAILED(create_pt(a.session, &pci, &a.passthrough))) { log_line("passthrough unavailable"); a.passthrough = XR_NULL_HANDLE; return; }
    XrPassthroughLayerCreateInfoFB lci{XR_TYPE_PASSTHROUGH_LAYER_CREATE_INFO_FB};
    lci.passthrough = a.passthrough;
    lci.flags = XR_PASSTHROUGH_IS_RUNNING_AT_CREATION_BIT_FB;
    lci.purpose = XR_PASSTHROUGH_LAYER_PURPOSE_RECONSTRUCTION_FB;
    if (XR_FAILED(create_layer(a.session, &lci, &a.pt_layer))) { log_line("passthrough layer unavailable"); a.pt_layer = XR_NULL_HANDLE; }
}

bool make_action(App& a, XrActionType type, const char* name, XrAction& out, bool both_hands = false) {
    XrActionCreateInfo ai{XR_TYPE_ACTION_CREATE_INFO};
    ai.actionType = type;
    std::strcpy(ai.actionName, name);
    std::strcpy(ai.localizedActionName, name);
    if (both_hands) { ai.countSubactionPaths = 2; ai.subactionPaths = a.hand_path; }
    XR(xrCreateAction(a.action_set, &ai, &out));
    return true;
}


bool create_actions(App& a) {
    XrActionSetCreateInfo si{XR_TYPE_ACTION_SET_CREATE_INFO};
    std::strcpy(si.actionSetName, "teleop");
    std::strcpy(si.localizedActionSetName, "teleop");
    XR(xrCreateActionSet(a.instance, &si, &a.action_set));
    XR(xrStringToPath(a.instance, "/user/hand/left", &a.hand_path[0]));
    XR(xrStringToPath(a.instance, "/user/hand/right", &a.hand_path[1]));

    if (!make_action(a, XR_ACTION_TYPE_FLOAT_INPUT, "trigger", a.trigger) ||
        !make_action(a, XR_ACTION_TYPE_FLOAT_INPUT, "squeeze", a.squeeze) ||
        !make_action(a, XR_ACTION_TYPE_VECTOR2F_INPUT, "stick", a.stick, true) ||
        !make_action(a, XR_ACTION_TYPE_POSE_INPUT, "grip_pose", a.grip_pose, true) ||
        !make_action(a, XR_ACTION_TYPE_POSE_INPUT, "aim_pose", a.aim_pose) ||
        !make_action(a, XR_ACTION_TYPE_VIBRATION_OUTPUT, "haptic", a.haptic) ||
        !make_action(a, XR_ACTION_TYPE_BOOLEAN_INPUT, "btn_a", a.btn_a.a) ||
        !make_action(a, XR_ACTION_TYPE_BOOLEAN_INPUT, "btn_b", a.btn_b.a) ||
        !make_action(a, XR_ACTION_TYPE_BOOLEAN_INPUT, "btn_x", a.btn_x.a) ||
        !make_action(a, XR_ACTION_TYPE_BOOLEAN_INPUT, "btn_y", a.btn_y.a) ||
        !make_action(a, XR_ACTION_TYPE_BOOLEAN_INPUT, "btn_stick", a.btn_stick.a) ||
        !make_action(a, XR_ACTION_TYPE_BOOLEAN_INPUT, "btn_menu", a.btn_menu.a) ||
        !make_action(a, XR_ACTION_TYPE_BOOLEAN_INPUT, "btn_lstick", a.btn_lstick.a))
        return false;

    struct B { XrAction act; const char* path; };
    B binds[] = {{a.trigger, "/user/hand/right/input/trigger/value"},
                 {a.squeeze, "/user/hand/right/input/squeeze/value"},
                 {a.stick, "/user/hand/left/input/thumbstick"},
                 {a.stick, "/user/hand/right/input/thumbstick"},
                 {a.grip_pose, "/user/hand/left/input/grip/pose"},
                 {a.grip_pose, "/user/hand/right/input/grip/pose"},
                 {a.aim_pose, "/user/hand/right/input/aim/pose"},
                 {a.haptic, "/user/hand/right/output/haptic"},
                 {a.btn_a.a, "/user/hand/right/input/a/click"},
                 {a.btn_b.a, "/user/hand/right/input/b/click"},
                 {a.btn_x.a, "/user/hand/left/input/x/click"},
                 {a.btn_y.a, "/user/hand/left/input/y/click"},
                 {a.btn_stick.a, "/user/hand/right/input/thumbstick/click"},
                 {a.btn_menu.a, "/user/hand/left/input/menu/click"},
                 {a.btn_lstick.a, "/user/hand/left/input/thumbstick/click"}};
    std::vector<XrActionSuggestedBinding> sb;
    for (auto& b : binds) {
        XrPath p;
        XR(xrStringToPath(a.instance, b.path, &p));
        sb.push_back({b.act, p});
    }
    XrPath profile;
    XR(xrStringToPath(a.instance, "/interaction_profiles/oculus/touch_controller", &profile));
    XrInteractionProfileSuggestedBinding ps{XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
    ps.interactionProfile = profile;
    ps.suggestedBindings = sb.data();
    ps.countSuggestedBindings = static_cast<uint32_t>(sb.size());
    XR(xrSuggestInteractionProfileBindings(a.instance, &ps));

    XrActionSpaceCreateInfo as{XR_TYPE_ACTION_SPACE_CREATE_INFO};
    as.poseInActionSpace.orientation.w = 1;
    as.action = a.grip_pose;
    for (int i = 0; i < 2; i++) {
        as.subactionPath = a.hand_path[i];
        XR(xrCreateActionSpace(a.session, &as, &a.grip_space[i]));
    }
    as.action = a.aim_pose;
    as.subactionPath = XR_NULL_PATH;
    XR(xrCreateActionSpace(a.session, &as, &a.aim_space));

    XrSessionActionSetsAttachInfo at{XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
    at.countActionSets = 1;
    at.actionSets = &a.action_set;
    XR(xrAttachSessionActionSets(a.session, &at));
    return true;
}

bool same_model(const DHTable& x, const DHTable& y) {
    for (int i = 0; i < 6; i++)
        if (std::fabs(x[i].alpha - y[i].alpha) > 1e-6 || std::fabs(x[i].a - y[i].a) > 1e-3 || std::fabs(x[i].d - y[i].d) > 1e-3 ||
            std::fabs(x[i].offset - y[i].offset) > 1e-6)
            return false;
    return true;
}

// Built-in Zu 7 shapes for the model in use (rebuilt if the robot reports different DH parameters).
void build_arm(App& a, const DHTable& dh) {
    zu7::Model m = zu7::build(dh);
    for (int k = 0; k < 7; k++)
        for (int f = 0; f < zu7::kFinishes; f++) a.arm.part[k][f].upload(m[k].v[f]);
    for (int j = 0; j < 6; j++) a.arm.ring[j].upload(zu7::ring_verts(j, dh));
    a.arm.built_for = dh;
}

void load_graphics(App& a) {
    std::string err;
    if (!a.shader.init(err)) log_line("shader error: " + err);
    a.cube.upload(gx::cube_verts());
    a.cyl.upload(gx::cylinder_verts());
    a.sphere.upload(gx::sphere_verts());
    build_arm(a, a.cfg.dh);
    int found = 0;
    const char* names[3] = {"_red", "_silver", "_cap"};  // from tools/step_to_meshes.py; plain linkN.stl = silver
    for (int i = 0; i < 7; i++) {
        for (int f = 0; f < 3; f++) {
            std::vector<std::string> suffixes = {names[f]};
            if (f == zu7::Silver) suffixes.push_back("");
            for (const auto& suffix : suffixes) {
                std::string e;
                auto v = gx::load_stl(g_dir + "/meshes/link" + std::to_string(i) + suffix + ".stl", e);
                if (!e.empty()) log_line(e);
                if (v.empty()) continue;
                gx::smooth_normals(v);
                a.arm.stl[i][f].upload(v);
                a.arm.has_stl[i] = true;
                break;
            }
        }
        found += a.arm.has_stl[i];
    }
    log_line("CAD meshes loaded: " + std::to_string(found) + " of 7 (built-in Zu 7 model used for the rest)");
}

// ---------------- per frame ----------------

bool locate(App& a, XrSpace s, XrTime t, Pose& out, bool& tracked) {
    XrSpaceLocation loc{XR_TYPE_SPACE_LOCATION};
    if (XR_FAILED(xrLocateSpace(s, a.space, t, &loc))) return false;
    const XrSpaceLocationFlags need = XR_SPACE_LOCATION_POSITION_VALID_BIT | XR_SPACE_LOCATION_ORIENTATION_VALID_BIT;
    if ((loc.locationFlags & need) != need) return false;
    tracked = (loc.locationFlags & XR_SPACE_LOCATION_POSITION_TRACKED_BIT) && (loc.locationFlags & XR_SPACE_LOCATION_ORIENTATION_TRACKED_BIT);
    out.p = v3(loc.pose.position);
    out.R = quat_to_M3(loc.pose.orientation);
    return true;
}

void read_button(App& a, Button& b, bool focused) {
    XrActionStateGetInfo gi{XR_TYPE_ACTION_STATE_GET_INFO};
    gi.action = b.a;
    XrActionStateBoolean s{XR_TYPE_ACTION_STATE_BOOLEAN};
    bool now = focused && XR_SUCCEEDED(xrGetActionStateBoolean(a.session, &gi, &s)) && s.isActive && s.currentState;
    b.pressed = now && !b.down;
    b.down = now;
}

float read_float(App& a, XrAction act, bool focused) {
    XrActionStateGetInfo gi{XR_TYPE_ACTION_STATE_GET_INFO};
    gi.action = act;
    XrActionStateFloat s{XR_TYPE_ACTION_STATE_FLOAT};
    if (!focused || XR_FAILED(xrGetActionStateFloat(a.session, &gi, &s)) || !s.isActive) return 0;
    return s.currentState;
}

XrVector2f read_stick(App& a, int hand, bool focused) {
    XrActionStateGetInfo gi{XR_TYPE_ACTION_STATE_GET_INFO};
    gi.action = a.stick;
    gi.subactionPath = a.hand_path[hand];
    XrActionStateVector2f s{XR_TYPE_ACTION_STATE_VECTOR2F};
    if (!focused || XR_FAILED(xrGetActionStateVector2f(a.session, &gi, &s)) || !s.isActive) return {0, 0};
    return s.currentState;
}

V3 head_world(App& a) { return a.anchor.point_to_world(a.st.tcp); }

void snap_target(App& a) {
    a.target_p = head_world(a);
    a.target_R = a.anchor.rot_to_world(a.st.tcpR);
    a.grabbed = false;
}

// Not moving: tell the controller so it holds (keeps the current mode's streaming going).
void idle(App& a) {
    if (a.mode == UiMode::Joint) a.ctl->on_joint(false, a.sel_joint, 0);
    else a.ctl->on_cmd(a.mode == UiMode::Grab ? Mode::Grab : Mode::Mirror, false, {}, M3{});
}

void make_controller(App& a) {
    a.ctl.reset();  // stops the old robot connection first
    a.ctl = std::make_unique<Controller>(a.cfg, log_line);
    a.preview = std::make_unique<Limiter>(a.cfg);
    a.st = a.ctl->state();
    snap_target(a);
}

std::string ip_string(const int ip[4]) {
    return std::to_string(ip[0]) + "." + std::to_string(ip[1]) + "." + std::to_string(ip[2]) + "." + std::to_string(ip[3]);
}

void open_panel(App& a) {
    a.panel = true;
    a.panel_row = 0;
    a.p_sim = a.cfg.sim;
    a.p_speed = static_cast<int>(a.cfg.max_lin_speed_mm_s);
    int ip[4];
    if (std::sscanf(a.cfg.robot_ip.c_str(), "%d.%d.%d.%d", &ip[0], &ip[1], &ip[2], &ip[3]) == 4)
        for (int i = 0; i < 4; i++) a.p_ip[i] = ip[i];
}

void apply_panel(App& a) {
    std::string text = read_file(g_dir + "/config.txt");
    if (text.empty()) text = kDefaultConfig;
    text = set_config_value(text, "sim", a.p_sim ? "1" : "0");
    text = set_config_value(text, "robot_ip", ip_string(a.p_ip));
    text = set_config_value(text, "max_lin_speed_mm_s", std::to_string(a.p_speed));
    std::ofstream(g_dir + "/config.txt") << text;
    a.ctl.reset();  // the controller holds a reference to cfg: stop it before changing cfg
    a.cfg = Config();
    a.cfg.parse(text);
    log_line(std::string("setup applied: ") + (a.p_sim ? "simulation" : "robot " + ip_string(a.p_ip)));
    make_controller(a);
    a.panel = false;
}

void update_panel(App& a, bool focused) {
    double now = now_s();
    XrVector2f l = read_stick(a, 0, focused);
    a.panel_row = std::clamp(a.panel_row - a.panel_rows.update(l.y, now), 0, 6);
    int d = a.panel_vals.update(l.x, now);
    if (a.panel_row == 0 && d) a.p_sim = !a.p_sim;
    if (a.panel_row >= 1 && a.panel_row <= 4 && d) a.p_ip[a.panel_row - 1] = (a.p_ip[a.panel_row - 1] + d + 256) % 256;
    if (a.panel_row == 5 && d) a.p_speed = std::clamp(a.p_speed + 25 * d, 25, 500);
    if (a.btn_lstick.pressed || (a.panel_row == 6 && d > 0)) {
        if (a.panel_row == 6) apply_panel(a);
        else if (a.panel_row == 0) a.p_sim = !a.p_sim;
    }
}

void update(App& a, XrTime t) {
    bool focused = a.state == XR_SESSION_STATE_FOCUSED;
    if (focused) {
        XrActiveActionSet aas{a.action_set, XR_NULL_PATH};
        XrActionsSyncInfo sync{XR_TYPE_ACTIONS_SYNC_INFO};
        sync.countActiveActionSets = 1;
        sync.activeActionSets = &aas;
        focused = XR_SUCCEEDED(xrSyncActions(a.session, &sync));
    }
    for (Button* b : {&a.btn_a, &a.btn_b, &a.btn_x, &a.btn_y, &a.btn_stick, &a.btn_menu, &a.btn_lstick}) read_button(a, *b, focused);
    float trig = read_float(a, a.trigger, focused), sq = read_float(a, a.squeeze, focused);
    XrVector2f rs = read_stick(a, 1, focused);

    Pose right, left, aim;
    bool r_tracked = false, l_tracked = false, a_tracked = false;
    bool have_r = locate(a, a.grip_space[1], t, right, r_tracked);
    bool have_l = locate(a, a.grip_space[0], t, left, l_tracked);
    bool have_aim = locate(a, a.aim_space, t, aim, a_tracked);
    (void)l_tracked; (void)a_tracked;

    a.st = a.ctl->state();
    if (!same_model(a.st.model, a.arm.built_for)) build_arm(a, a.st.model);  // robot reported its own DH

    if (a.btn_x.pressed) a.ctl->estop("X pressed on headset");
    if (a.btn_menu.pressed) { if (a.panel) a.panel = false; else open_panel(a); }
    if (a.btn_y.down) {
        double now = now_s();
        if (a.y_held_since < 0) a.y_held_since = now;
        else if (now - a.y_held_since > 2.0) { a.ctl->reset(); a.y_held_since = 1e18; }
    } else {
        a.y_held_since = -1;
    }

    bool deadman = focused && !a.panel && have_r && r_tracked && trig > 0.8f;
    if (a.panel) update_panel(a, focused);

    if (!deadman && !a.panel && a.btn_a.pressed && have_aim && a.anchor.place(aim.p, aim.R)) {
        save_anchor(a.anchor);
        snap_target(a);  // the old target means a different robot pose in the new frame
    }
    if (!deadman && !a.panel && a.btn_b.pressed) {
        a.mode = a.mode == UiMode::Mirror ? UiMode::Grab : a.mode == UiMode::Grab ? UiMode::Joint : UiMode::Mirror;
        snap_target(a);
    }

    a.show_ghost = false;
    a.near_head = false;
    if (a.mode == UiMode::Mirror) {
        if (have_r) a.ctl->on_cmd(Mode::Mirror, deadman, a.anchor.to_robot_mm(right.p), a.anchor.rot_to_robot(right.R));
        else idle(a);
    } else if (a.mode == UiMode::Grab) {
        if (a.btn_stick.pressed) snap_target(a);
        bool squeezing = sq > 0.7f && !a.panel;
        double reach = 0.12;
        a.near_head = have_r && (tk::norm(right.p - head_world(a)) < reach || tk::norm(right.p - a.target_p) < reach);
        if (squeezing && !a.grabbed && a.near_head) {
            if (tk::norm(right.p - a.target_p) >= reach) snap_target(a);  // grabbed the robot head itself
            a.grabbed = true;
            a.grab_off_p = right.R.T() * (a.target_p - right.p);
            a.grab_off_R = right.R.T() * a.target_R;
        }
        if (!squeezing) a.grabbed = false;
        if (a.grabbed && have_r) {
            a.target_p = right.p + right.R * a.grab_off_p;
            a.target_R = right.R * a.grab_off_R;
        }
        V3 tp = a.anchor.to_robot_mm(a.target_p);
        M3 tR = a.anchor.rot_to_robot(a.target_R);
        a.ctl->on_cmd(Mode::Grab, deadman, tp, tR);
        // ghost: where the whole arm will end up (same workspace clamp as the controller)
        V3 clamped = a.preview->clamp_workspace(tp);
        if (tk::norm(clamped - a.st.tcp) > 3 || tk::norm(log_so3(tR * a.st.tcpR.T())) > 0.03) {
            a.ghost_q = ik(clamped, tR, a.st.q, a.st.model, a.cfg.joint_limits, 40);
            a.show_ghost = true;
        }
    } else {  // Joint
        a.sel_joint = std::clamp(a.sel_joint + a.joint_step.update(rs.x, now_s()), 0, 5);
        float y = std::fabs(rs.y) > 0.15f ? (rs.y - (rs.y > 0 ? 0.15f : -0.15f)) / 0.85f : 0.f;
        a.ctl->on_joint(deadman, a.sel_joint, y);
        for (int i = 0; i < 6; i++)
            if (std::fabs(a.st.target_q[i] - a.st.q[i]) > 0.002) a.show_ghost = true;
        a.ghost_q = a.st.target_q;
    }

    double now = now_s();
    if (focused && now > a.next_haptic && (a.st.engaged || (a.mode == UiMode::Grab && a.near_head && !a.grabbed))) {
        a.next_haptic = now + (a.st.engaged ? 0.1 : 0.4);
        XrHapticVibration v{XR_TYPE_HAPTIC_VIBRATION};
        v.amplitude = a.st.engaged ? 0.15f : 0.08f;
        v.duration = 40000000;  // ns
        v.frequency = XR_FREQUENCY_UNSPECIFIED;
        XrHapticActionInfo hi{XR_TYPE_HAPTIC_ACTION_INFO};
        hi.action = a.haptic;
        xrApplyHapticFeedback(a.session, &hi, reinterpret_cast<XrHapticBaseHeader*>(&v));
    }

    // HUD text above the left controller
    std::vector<std::string> lines;
    if (a.panel) {
        const char* m = "> ";
        auto row = [&](int r, const std::string& s) { lines.push_back((a.panel_row == r ? m : "  ") + s); };
        lines.push_back("SETUP  (LEFT STICK, MENU = CLOSE)");
        row(0, std::string("ROBOT:  ") + (a.p_sim ? "SIMULATION" : "REAL ROBOT"));
        for (int i = 0; i < 4; i++) row(1 + i, "IP PART " + std::to_string(i + 1) + ":  " + std::to_string(a.p_ip[i]));
        row(5, "MAX SPEED:  " + std::to_string(a.p_speed) + " MM/S");
        row(6, "APPLY + CONNECT  (PUSH RIGHT)");
        lines.push_back("IP " + ip_string(a.p_ip));
    } else {
        lines.push_back(std::string(a.st.sim ? "SIM" : "REAL") + " | " + mode_name(a.mode) + " | " +
                        (a.st.busy ? "SWITCHING" : a.st.engaged ? "MOVING" : "HOLD"));
        if (a.st.estop) lines.push_back("E-STOP: HOLD Y 2S TO RESET");
        gx::wrap(a.st.msg, 30, lines, 8);
        if (a.mode == UiMode::Joint) {
            for (int r = 0; r < 2; r++) {
                std::string l;
                for (int i = r * 3; i < r * 3 + 3; i++) {
                    char b[24];
                    std::snprintf(b, sizeof b, "%sJ%d %6.1f%s ", i == a.sel_joint ? "[" : " ", i + 1, a.st.q[i] / kDeg, i == a.sel_joint ? "]" : " ");
                    l += b;
                }
                lines.push_back(l);
            }
        } else if (a.mode == UiMode::Grab) {
            lines.push_back(a.grabbed ? "HOLDING TARGET - TRIGGER TO FOLLOW" : a.near_head ? "SQUEEZE GRIP TO GRAB" : "REACH FOR THE ROBOT HEAD");
        }
        if (!a.cfg.warnings.empty()) lines.push_back("CONFIG: " + std::to_string(a.cfg.warnings.size()) + " ERROR(S), SEE LOG.TXT");
        lines.push_back("MENU = SETUP   B = MODE");
    }
    std::string hud;
    for (auto& l : lines) hud += l + "\n";
    if (hud != a.hud_text) {  // rebuild the text mesh only when it changes
        a.hud_text = hud;
        a.text.upload(gx::text_verts(lines), GL_DYNAMIC_DRAW);
        a.text_lines = lines.size();
    }
    if (have_l) {
        // text plane faces back toward the user, tilted up, just above the controller
        gx::Mat4 base = gx::from_pose(left.R, left.p);
        M3 tilt = exp_so3({-0.6, 0, 0});
        gx::Mat4 off = gx::mul(gx::translate(-0.1f, 0.14f, -0.03f), gx::from_pose(tilt, {}));
        a.text_model_valid = true;
        a.text_model = gx::mul(gx::mul(base, off), gx::scale(0.001f, 0.001f, 0.001f));
    } else {
        a.text_model_valid = false;
    }
}

// ---------------- drawing ----------------

const gx::Color kRed{0.76f, 0.09f, 0.09f, 1}, kSilver{0.80f, 0.81f, 0.83f, 1}, kCap{0.20f, 0.20f, 0.22f, 1};

gx::Color state_color(const Controller::State& s) {
    if (s.estop) return {1.0f, 0.15f, 0.12f, 1};
    if (s.engaged) return {0.25f, 1.0f, 0.4f, 1};
    if (s.busy) return {1.0f, 0.75f, 0.1f, 1};
    return {0.25f, 0.55f, 1.0f, 1};
}

// One arm at joints q. ghost = translucent blue preview of where the arm is going.
void draw_arm(App& a, const gx::Mat4& vp, const Joints& q, bool ghost) {
    const auto& s = a.st;
    Frames f = fk_frames(q, s.model);
    gx::Mat4 base = a.anchor.mat();  // robot base frame (mm) -> world (m)
    gx::Color g{0.35f, 0.65f, 1.0f, 0.32f};
    for (int k = 0; k < 7; k++) {
        gx::Mat4 m = gx::mul(base, gx::from_pose(f[k].R, f[k].p));
        if (a.arm.has_stl[k]) {
            a.shader.draw(a.arm.stl[k][zu7::Red], vp, m, ghost ? g : kRed);
            a.shader.draw(a.arm.stl[k][zu7::Silver], vp, m, ghost ? g : kSilver);
            a.shader.draw(a.arm.stl[k][zu7::Cap], vp, m, ghost ? g : kCap);
            continue;
        }
        a.shader.draw(a.arm.part[k][zu7::Red], vp, m, ghost ? g : kRed);
        a.shader.draw(a.arm.part[k][zu7::Silver], vp, m, ghost ? g : kSilver);
        a.shader.draw(a.arm.part[k][zu7::Cap], vp, m, ghost ? g : kCap);
        if (!ghost) a.shader.draw(a.arm.part[k][zu7::Glow], vp, m, state_color(s), false);
    }
    if (!ghost && a.mode == UiMode::Joint) {
        int j = a.sel_joint;
        a.shader.draw(a.arm.ring[j], vp, gx::mul(base, gx::from_pose(f[j + 1].R, f[j + 1].p)), {1.0f, 0.85f, 0.1f, 1}, false);
    }
}

void draw_scene(App& a, const gx::Mat4& vp) {
    const auto& s = a.st;
    draw_arm(a, vp, s.q, false);

    if (a.cfg.show_skeleton) {
        for (int i = 0; i < 7; i++) {
            V3 w = a.anchor.point_to_world(s.frames[i].p);
            a.shader.draw(a.sphere, vp, gx::mul(gx::translate(w.x, w.y, w.z), gx::scale(0.016f, 0.016f, 0.016f)), {1, 1, 0, 1});
            if (i < 6) a.shader.draw(a.cyl, vp, gx::segment(w, a.anchor.point_to_world(s.frames[i + 1].p), 0.008f), {1, 1, 0, 1});
        }
    }

    if (a.mode == UiMode::Grab) {
        V3 g = a.target_p;
        gx::Color c = a.grabbed ? gx::Color{1, 1, 0.5f, 1} : gx::Color{1, 0.8f, 0, 1};
        a.shader.draw(a.sphere, vp, gx::mul(gx::translate(g.x, g.y, g.z), gx::scale(0.03f, 0.03f, 0.03f)), c);
        gx::Color axis[3] = {{1, 0.15f, 0.15f, 1}, {0.15f, 1, 0.15f, 1}, {0.2f, 0.4f, 1, 1}};  // tool X, Y, Z (approach)
        for (int k = 0; k < 3; k++) a.shader.draw(a.cyl, vp, gx::segment(g, g + a.target_R.col(k) * 0.07, 0.006f), axis[k]);
    }

    if (a.text_model_valid && a.text.count) {
        float h = 9.0f * static_cast<float>(a.text_lines) + 6;  // dark backing panel behind the text
        a.shader.draw(a.cube, vp, gx::mul(a.text_model, gx::mul(gx::translate(99, 3 - h / 2, -2), gx::scale(210, h, 1))),
                      {0.05f, 0.05f, 0.07f, 1}, false);
        a.shader.draw(a.text, vp, a.text_model, a.panel ? gx::Color{1, 1, 1, 1} : state_color(s), false);
    }
}

// Translucent things last, without writing depth, so the solid arm shows through.
void draw_translucent(App& a, const gx::Mat4& vp) {
    const auto& s = a.st;
    glEnable(GL_BLEND);
    glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);  // premultiplied
    glDepthMask(GL_FALSE);
    if (a.show_ghost) draw_arm(a, vp, a.ghost_q, true);
    if (a.mode == UiMode::Grab && a.near_head && !a.grabbed) {  // halo: "you can grab here"
        V3 h = head_world(a);
        a.shader.draw(a.sphere, vp, gx::mul(gx::translate(h.x, h.y, h.z), gx::scale(0.16f, 0.16f, 0.16f)), {0.3f, 0.9f, 1.0f, 0.18f});
    }
    // blue disc at the robot base, so you can see where it is placed
    V3 b = a.anchor.pos;
    a.shader.draw(a.cyl, vp, gx::mul(gx::translate(b.x, b.y - 0.004f, b.z), gx::scale(0.24f, 0.003f, 0.24f)), {0.2f, 0.4f, 0.9f, 0.35f});
    (void)s;
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
}

bool render(App& a, XrTime t, std::vector<XrCompositionLayerProjectionView>& pviews) {
    XrViewLocateInfo li{XR_TYPE_VIEW_LOCATE_INFO};
    li.viewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
    li.displayTime = t;
    li.space = a.space;
    XrViewState vs{XR_TYPE_VIEW_STATE};
    std::array<XrView, 2> views{{{XR_TYPE_VIEW}, {XR_TYPE_VIEW}}};
    uint32_t n = 0;
    if (XR_FAILED(xrLocateViews(a.session, &li, &vs, 2, &n, views.data())) || n != 2) return false;
    if (!(vs.viewStateFlags & XR_VIEW_STATE_POSITION_VALID_BIT) || !(vs.viewStateFlags & XR_VIEW_STATE_ORIENTATION_VALID_BIT)) return false;

    pviews.assign(2, {XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW});
    glUseProgram(a.shader.prog);
    glUniform1f(a.shader.u_gamma, a.srgb ? 2.2f : 1.0f);
    for (int i = 0; i < 2; i++) {
        auto& e = a.eyes[i];
        uint32_t idx = 0;
        XrSwapchainImageAcquireInfo ai{XR_TYPE_SWAPCHAIN_IMAGE_ACQUIRE_INFO};
        if (XR_FAILED(xrAcquireSwapchainImage(e.swapchain, &ai, &idx))) return false;
        XrSwapchainImageWaitInfo wi{XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
        wi.timeout = XR_INFINITE_DURATION;
        xrWaitSwapchainImage(e.swapchain, &wi);

        glBindFramebuffer(GL_FRAMEBUFFER, a.fbo);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, e.images[idx].image, 0);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, e.depth);
        glViewport(0, 0, e.w, e.h);
        bool pt = a.pt_layer != XR_NULL_HANDLE;
        glClearColor(pt ? 0.f : 0.12f, pt ? 0.f : 0.12f, pt ? 0.f : 0.14f, pt ? 0.f : 1.f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glEnable(GL_DEPTH_TEST);
        glEnable(GL_CULL_FACE);
        glCullFace(GL_BACK);
        glFrontFace(GL_CCW);

        const XrFovf& f = views[i].fov;
        gx::Mat4 proj = gx::projection(f.angleLeft, f.angleRight, f.angleUp, f.angleDown, 0.05f, 50.f);
        gx::Mat4 view = gx::invert_rigid(gx::from_pose(quat_to_M3(views[i].pose.orientation), v3(views[i].pose.position)));
        glDisable(GL_CULL_FACE);  // STL files and text quads don't have reliable winding
        glUniform3f(a.shader.u_eye, views[i].pose.position.x, views[i].pose.position.y, views[i].pose.position.z);
        gx::Mat4 vp = gx::mul(proj, view);
        draw_scene(a, vp);
        draw_translucent(a, vp);

        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        XrSwapchainImageReleaseInfo ri{XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO};
        xrReleaseSwapchainImage(e.swapchain, &ri);

        pviews[i].pose = views[i].pose;
        pviews[i].fov = views[i].fov;
        pviews[i].subImage.swapchain = e.swapchain;
        pviews[i].subImage.imageRect = {{0, 0}, {e.w, e.h}};
        pviews[i].subImage.imageArrayIndex = 0;
    }
    return true;
}


void handle_xr_events(App& a) {
    XrEventDataBuffer ev{XR_TYPE_EVENT_DATA_BUFFER};
    while (xrPollEvent(a.instance, &ev) == XR_SUCCESS) {
        if (ev.type == XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED) {
            auto* sc = reinterpret_cast<XrEventDataSessionStateChanged*>(&ev);
            a.state = sc->state;
            if (a.state == XR_SESSION_STATE_READY) {
                XrSessionBeginInfo bi{XR_TYPE_SESSION_BEGIN_INFO};
                bi.primaryViewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
                a.running = XR_SUCCEEDED(xrBeginSession(a.session, &bi));
            } else if (a.state == XR_SESSION_STATE_STOPPING) {
                xrEndSession(a.session);
                a.running = false;
            } else if (a.state == XR_SESSION_STATE_EXITING || a.state == XR_SESSION_STATE_LOSS_PENDING) {
                a.exit = true;
            }
        } else if (ev.type == XR_TYPE_EVENT_DATA_INSTANCE_LOSS_PENDING) {
            a.exit = true;
        }
        ev = {XR_TYPE_EVENT_DATA_BUFFER};
    }
}

void frame(App& a) {
    XrFrameWaitInfo wi{XR_TYPE_FRAME_WAIT_INFO};
    XrFrameState fs{XR_TYPE_FRAME_STATE};
    if (XR_FAILED(xrWaitFrame(a.session, &wi, &fs))) return;
    XrFrameBeginInfo bi{XR_TYPE_FRAME_BEGIN_INFO};
    if (XR_FAILED(xrBeginFrame(a.session, &bi))) return;

    update(a, fs.predictedDisplayTime);

    std::vector<XrCompositionLayerBaseHeader*> layers;
    XrCompositionLayerPassthroughFB pt{XR_TYPE_COMPOSITION_LAYER_PASSTHROUGH_FB};
    XrCompositionLayerProjection proj{XR_TYPE_COMPOSITION_LAYER_PROJECTION};
    std::vector<XrCompositionLayerProjectionView> pviews;
    if (a.pt_layer != XR_NULL_HANDLE) {
        pt.layerHandle = a.pt_layer;
        pt.flags = XR_COMPOSITION_LAYER_BLEND_TEXTURE_SOURCE_ALPHA_BIT;
        pt.space = XR_NULL_HANDLE;
        layers.push_back(reinterpret_cast<XrCompositionLayerBaseHeader*>(&pt));
    }
    if (fs.shouldRender && render(a, fs.predictedDisplayTime, pviews)) {
        proj.space = a.space;
        proj.layerFlags = a.pt_layer != XR_NULL_HANDLE ? XrCompositionLayerFlags(XR_COMPOSITION_LAYER_BLEND_TEXTURE_SOURCE_ALPHA_BIT) : XrCompositionLayerFlags(0);
        proj.viewCount = 2;
        proj.views = pviews.data();
        layers.push_back(reinterpret_cast<XrCompositionLayerBaseHeader*>(&proj));
    }
    XrFrameEndInfo ei{XR_TYPE_FRAME_END_INFO};
    ei.displayTime = fs.predictedDisplayTime;
    ei.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
    ei.layerCount = static_cast<uint32_t>(layers.size());
    ei.layers = layers.data();
    xrEndFrame(a.session, &ei);
}

void on_app_cmd(android_app* app, int32_t cmd) {
    auto* a = static_cast<App*>(app->userData);
    if (cmd == APP_CMD_RESUME) a->resumed = true;
    if (cmd == APP_CMD_PAUSE) a->resumed = false;
}


bool start(App& a) {
    const char* dir = a.android->activity->externalDataPath ? a.android->activity->externalDataPath : a.android->activity->internalDataPath;
    g_dir = dir ? dir : "/data/local/tmp";
    mkdirs(g_dir + "/meshes");
    { std::ofstream(g_dir + "/log.txt", std::ios::trunc) << "JAKA Teleop started\n"; }

    std::string user = read_file(g_dir + "/config.txt");
    if (user.empty()) {
        std::ofstream(g_dir + "/config.txt") << kDefaultConfig;
        log_line("wrote default config.txt");
    }
    a.cfg.parse(user);
    for (auto& w : a.cfg.warnings) log_line("config.txt " + w + " (default kept)");
    load_anchor(a.anchor);

    if (!init_loader(a) || !create_instance(a) || !init_egl(a) || !create_session(a) || !create_swapchains(a) || !create_actions(a)) return false;
    create_passthrough(a);
    load_graphics(a);
    make_controller(a);
    return true;
}

void teardown(App& a) {
    a.ctl.reset();  // stops the robot and closes the connection first
    if (a.session) xrDestroySession(a.session);
    if (a.instance) xrDestroyInstance(a.instance);
    if (a.egl_display != EGL_NO_DISPLAY) {
        eglMakeCurrent(a.egl_display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        if (a.egl_surface != EGL_NO_SURFACE) eglDestroySurface(a.egl_display, a.egl_surface);
        if (a.egl_context != EGL_NO_CONTEXT) eglDestroyContext(a.egl_display, a.egl_context);
        eglTerminate(a.egl_display);
    }
}

}  // namespace

void android_main(android_app* app) {
    JNIEnv* env = nullptr;
    app->activity->vm->AttachCurrentThread(&env, nullptr);
    App a;
    a.android = app;
    app->userData = &a;
    app->onAppCmd = on_app_cmd;

    bool ok = start(a);
    if (!ok) log_line("startup failed - see the FATAL line above");

    while (!app->destroyRequested) {
        for (;;) {
            int events = 0;
            android_poll_source* src = nullptr;
            int timeout = (!ok || (!a.resumed && !a.running)) ? 100 : 0;
            if (ALooper_pollOnce(timeout, nullptr, &events, reinterpret_cast<void**>(&src)) < 0) break;
            if (src) src->process(app, src);
            if (app->destroyRequested) break;
        }
        if (!ok || app->destroyRequested) continue;
        handle_xr_events(a);
        if (a.exit) { ANativeActivity_finish(app->activity); ok = false; continue; }
        if (a.running) frame(a);
        else idle(a);  // not visible: never move
    }
    teardown(a);
    app->activity->vm->DetachCurrentThread();
}
