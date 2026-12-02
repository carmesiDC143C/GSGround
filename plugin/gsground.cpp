// GS Ground for 3ds Max: procedural object that turns a Gaussian splat capture (.ply)
// into a clean, ground-only mesh. All processing lives in the SDK-independent core library
// (core/), this file is only the 3ds Max side: parameter block, panel, mesh output.
//
// Create > Geometry > GS Tools > GS Ground. Click in a viewport, then pick the PLY.

#include <max.h>
#include <iparamb2.h>
#include <iparamm2.h>
#include <simpobj.h>
#include <splshape.h>
#include <triobj.h>
#include <commdlg.h>
#include <maxscript/maxscript.h>
#include <AssetManagement/AssetUser.h>
#include <units.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <sstream>
#include <string>

#include "gsg/pipeline.h"
#include "generated/resource.h"

#define GSGROUND_CLASS_ID Class_ID(0x5a1c7e21, 0x3b9d4f03)
#define PBLOCK_REF 0

static HINSTANCE hInstance = nullptr;
static DWORD g_mainThread = 0;

static const MCHAR* GetString(int id) {
    static MCHAR buf[1024];
    if (hInstance && LoadString(hInstance, id, buf, _countof(buf))) return buf;
    return _M("");
}

// ------------------------------------------------------------------ string helpers
static std::string ToUtf8(const MCHAR* w) {
    if (!w || !*w) return std::string();
    int n = WideCharToMultiByte(CP_UTF8, 0, w, -1, nullptr, 0, nullptr, nullptr);
    std::string s((size_t)n, '\0');
    WideCharToMultiByte(CP_UTF8, 0, w, -1, &s[0], n, nullptr, nullptr);
    s.resize((size_t)n - 1);
    return s;
}

static std::wstring ToWide(const std::string& s) {
    if (s.empty()) return std::wstring();
    int n = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), -1, nullptr, 0);
    std::wstring w((size_t)n, L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.c_str(), -1, &w[0], n);
    w.resize((size_t)n - 1);
    return w;
}

static std::wstring Thousands(double v) {
    std::wstring s = std::to_wstring((long long)(v + 0.5));
    for (int i = (int)s.size() - 3; i > 0; i -= 3) s.insert((size_t)i, L",");
    return s;
}

// ------------------------------------------------------------------ progress bar
static DWORD WINAPI DummyProgressFn(LPVOID) { return 0; }

class MaxProgress {
public:
    explicit MaxProgress(bool show) {
        if (show && GetCurrentThreadId() == g_mainThread) {
            GetCOREInterface()->ProgressStart(_M("GS Ground"), TRUE, DummyProgressFn, nullptr);
            active_ = true;
        }
    }
    ~MaxProgress() {
        if (active_) {
            GetCOREInterface()->ProgressEnd();
            GetCOREInterface()->SetCancel(FALSE);
        }
    }
    bool operator()(double f, const std::string& msg) {
        if (!active_) return true;
        std::wstring w = ToWide(msg);
        GetCOREInterface()->ProgressUpdate((int)(f * 100.0), FALSE, w.c_str());
        return !GetCOREInterface()->GetCancel();
    }

private:
    bool active_ = false;
};

// ------------------------------------------------------------------ class descriptor
class GSGroundClassDesc : public ClassDesc2 {
public:
    int IsPublic() override { return TRUE; }
    void* Create(BOOL loading = FALSE) override;
    const MCHAR* ClassName() override { return GetString(IDS_CLASS_NAME); }
    const MCHAR* NonLocalizedClassName() override { return _M("GS Ground"); }
    SClass_ID SuperClassID() override { return GEOMOBJECT_CLASS_ID; }
    Class_ID ClassID() override { return GSGROUND_CLASS_ID; }
    const MCHAR* Category() override { return GetString(IDS_CATEGORY); }
    const MCHAR* InternalName() override { return _M("GSGround"); }
    HINSTANCE HInstance() override { return hInstance; }
};

static GSGroundClassDesc gsgDesc;

// ------------------------------------------------------------------ parameter block
enum { gsg_params };
#define GSG_PB_ENUM
#include "generated/pb_params.inc"
#undef GSG_PB_ENUM

static const MCHAR* kSceneTypes[] = {_M("General"), _M("Flat urban"), _M("Natural terrain"), _M("Indoor floor")};
static const MCHAR* kDisplay[] = {_M("Ground mesh"), _M("Ground / removed"), _M("Splat colors")};

class GSGroundObject;

class GSGAccessor : public PBAccessor {
public:
    void Set(PB2Value& v, ReferenceMaker* owner, ParamID id, int tabIndex, TimeValue t) override;
};
static GSGAccessor theGSGAccessor;

class GSGDlgProc : public ParamMap2UserDlgProc {
public:
    INT_PTR DlgProc(TimeValue t, IParamMap2* map, HWND hWnd, UINT msg, WPARAM wParam, LPARAM lParam) override;
    void DeleteThis() override {}
    static void Refresh(HWND hWnd, IParamBlock2* pb, GSGroundObject* obj);
};
static GSGDlgProc theGSGDlgProc;

static ParamBlockDesc2 gsg_pblock(
    gsg_params, _M("params"), 0, &gsgDesc, P_AUTO_CONSTRUCT + P_AUTO_UI, PBLOCK_REF,
    IDD_PANEL, IDS_PARAMS, 0, 0, &theGSGDlgProc,
#define GSG_PB_DESC
#include "generated/pb_params.inc"
#undef GSG_PB_DESC
    p_end);

#define GSG_PB_IO
#include "generated/pb_params.inc"
#undef GSG_PB_IO

// Finds a parameter by its MAXScript name on any parameter block of an object.
// All parameter blocks of an object: the ones it reports, plus any held as references or
// sub-anims (some objects don't implement NumParamBlocks / GetParamBlock).
static std::vector<IParamBlock2*> AllParamBlocks(Object* o) {
    std::vector<IParamBlock2*> out;
    auto add = [&](IParamBlock2* b) {
        if (b && b->GetDesc() && std::find(out.begin(), out.end(), b) == out.end()) out.push_back(b);
    };
    if (!o) return out;
    for (int i = 0; i < o->NumParamBlocks(); ++i) add(o->GetParamBlock(i));
    for (int i = 0; i < o->NumRefs(); ++i) {
        ReferenceTarget* r = o->GetReference(i);
        if (r && r->SuperClassID() == PARAMETER_BLOCK2_CLASS_ID) add(static_cast<IParamBlock2*>(r));
    }
    for (int i = 0; i < o->NumSubs(); ++i) {
        Animatable* a = o->SubAnim(i);
        if (a && a->SuperClassID() == PARAMETER_BLOCK2_CLASS_ID) add(static_cast<IParamBlock2*>(a));
    }
    return out;
}

// Finds a parameter by its MAXScript name on any parameter block of an object.
static bool FindSplatParam(Object* o, const MCHAR* name, IParamBlock2*& pb, ParamID& id) {
    for (IParamBlock2* b : AllParamBlocks(o)) {
        int idx = b->GetDesc()->NameToIndex(name);
        if (idx < 0) continue;
        pb = b;
        id = b->IndextoID(idx);
        return true;
    }
    return false;
}

// Import settings of the native 3ds Max 2027 GaussianSplat object (Up Axis, Units, File).
// The splat object shows its PLY rotated to Z-up and scaled to system units inside its own object
// space (its node transform stays identity), so GS Ground must apply the same to line up.
//   upAxis: 0 = +Y, 1 = -Y, 2 = +Z        units: 3ds Max unit types (0 in, 1 ft, 2 mi, 3 mm, 4 cm, 5 m, 6 km)
struct SplatInfo {
    bool ok = false;
    int coreUp = gsg::UP_POS_Z;  // up axis for ground detection
    int axisFix = 0;             // output rotation: 1 = +Y up -> Z up, 2 = -Y up -> Z up
    double meters = 0;           // meters per PLY unit (0 = unknown)
    std::wstring file;
};

// A "filename" parameter is stored as an asset reference, so GetStr returns nothing for it:
// read it through its AssetUser (full resolved path first), then fall back to the string forms.
static std::wstring ReadFileParam(IParamBlock2* pb, ParamID id, TimeValue t) {
    const ParamType2 type = (ParamType2)(pb->GetParameterType(id) & ~TYPE_TAB);
    if (type == TYPE_FILENAME) {
        MaxSDK::AssetManagement::AssetUser au = pb->GetAssetUser(id, t);
        if (au.GetId() != MaxSDK::AssetManagement::kInvalidId) {
            MSTR full;
            if (au.GetFullFilePath(full) && full.Length() > 0) return full.data();
            if (au.GetFileName().Length() > 0) return au.GetFileName().data();
        }
    }
    const MCHAR* src = nullptr;
    Interval iv = FOREVER;
    if (pb->GetValue(id, t, src, iv) && src && *src) return src;
    src = pb->GetStr(id, t);
    return src ? src : L"";
}

static SplatInfo ReadSplatInfo(INode* node, TimeValue t) {
    SplatInfo si;
    Object* o = node && node->GetObjectRef() ? node->GetObjectRef()->FindBaseObject() : nullptr;
    IParamBlock2* pb = nullptr;
    ParamID id = 0;
    if (!FindSplatParam(o, _M("upAxis"), pb, id)) return si;
    const int up = pb->GetInt(id, t);
    // The splat's "+Y Up" is the usual 3DGS / COLMAP convention, where the PLY's up is actually -Y
    // (verified on a Postshot capture: "+Y Up" lines up with GS Ground's -Y).
    static const int kCoreUp[3] = {gsg::UP_NEG_Y, gsg::UP_POS_Y, gsg::UP_POS_Z};
    static const int kAxisFix[3] = {2, 1, 0};
    if (up < 0 || up > 2) return si;
    si.ok = true;
    si.coreUp = kCoreUp[up];
    si.axisFix = kAxisFix[up];
    if (FindSplatParam(o, _M("units"), pb, id)) {
        static const double kMeters[7] = {0.0254, 0.3048, 1609.344, 0.001, 0.01, 1.0, 1000.0};
        const int u = pb->GetInt(id, t);
        if (u >= 0 && u <= 6) si.meters = kMeters[u];
    }
    if (FindSplatParam(o, _M("sourceFile"), pb, id)) si.file = ReadFileParam(pb, id, t);
    return si;
}

// Where PLY coordinates land in the GS Ground object's own space: rotate (axisFix), scale, offset.
struct Placement {
    double s = 1.0;
    int axisFix = 0;
    double off[3] = {0, 0, 0};
};

// Manual "Up axis" override in the panel: 0 = from the splat, 1..6 = +Z -Z +Y -Y +X -X, 7 = auto detect.
static const MCHAR* const kUpAxisItems[] = {_M("From splat"), _M("+Z"), _M("-Z"), _M("+Y"), _M("-Y"), _M("+X"), _M("-X"), _M("Auto detect")};
static int CoreUpForOverride(int ov) { return ov >= 1 && ov <= 6 ? ov - 1 : gsg::UP_AUTO; }  // UpAxis enum order
static int AxisFixForOverride(int ov) {
    static const int k[7] = {0, 0, 3, 1, 2, 4, 5};
    return ov >= 1 && ov <= 6 ? k[ov] : -1;
}

static bool IsSplatClass(Object* o) {
    if (!o) return false;
    MSTR cls;
    o->GetClassName(cls, false);
    std::wstring c(cls.data());
    return c.find(L"Splat") != std::wstring::npos || c.find(L"splat") != std::wstring::npos;
}

static double MetersPerSystemUnit() {
    double m = GetSystemUnitScale(UNITS_METERS);
    return m > 0 ? m : 1.0;
}

// ------------------------------------------------------------------ the object
class GSGroundObject : public SimpleObject2 {
public:
    static IObjParam* ip;
    static GSGroundObject* editOb;

    GSGroundObject() { gsgDesc.MakeAutoParamBlocks(this); }

    // --- Animatable / ReferenceTarget
    void DeleteThis() override { delete this; }
    Class_ID ClassID() override { return GSGROUND_CLASS_ID; }
    SClass_ID SuperClassID() override { return GEOMOBJECT_CLASS_ID; }
    void GetClassName(MSTR& s, bool localized = true) const override {
        s = localized ? GetString(IDS_CLASS_NAME) : _M("GS Ground");
    }
    const MCHAR* GetObjectName(bool localized = true) const override {
        return localized ? GetString(IDS_CLASS_NAME) : _M("GS Ground");
    }
    int NumParamBlocks() override { return 1; }
    IParamBlock2* GetParamBlock(int) override { return pblock2; }
    IParamBlock2* GetParamBlockByID(BlockID id) override { return pblock2 && pblock2->ID() == id ? pblock2 : nullptr; }

    RefTargetHandle Clone(RemapDir& remap) override {
        GSGroundObject* o = new GSGroundObject();
        o->ReplaceReference(PBLOCK_REF, remap.CloneRef(pblock2));
        o->result_ = result_;
        o->resultKey_ = resultKey_;
        o->hasResult_ = hasResult_;
        o->ivalid.SetEmpty();
        BaseClone(this, o, remap);
        return o;
    }

    RefResult NotifyRefChanged(const Interval& changeInt, RefTargetHandle hTarget, PartID& partID, RefMessage message,
                               BOOL propagate) override {
        // Moving the splat node we align to must not rebuild the mesh.
        // Only a pure transform change of that node is ignored; picking a new node still rebuilds.
        if (hTarget == pblock2 && message == REFMSG_CHANGE && pblock2->LastNotifyParamID() == pb_align_node &&
            partID == PART_TM)
            return REF_STOP;
        return SimpleObject2::NotifyRefChanged(changeInt, hTarget, partID, message, propagate);
    }

    // --- UI
    void BeginEditParams(IObjParam* iop, ULONG flags, Animatable* prev) override {
        SimpleObject2::BeginEditParams(iop, flags, prev);
        ip = iop;
        editOb = this;
        gsgDesc.BeginEditParams(iop, this, flags, prev);
    }
    void EndEditParams(IObjParam* iop, ULONG flags, Animatable* next) override {
        SimpleObject2::EndEditParams(iop, flags, next);
        gsgDesc.EndEditParams(iop, this, flags, next);
        editOb = nullptr;
        ip = nullptr;
    }
    void InvalidateUI() override {
        gsg_pblock.InvalidateUI(pblock2->LastNotifyParamID());
        RefreshPanel();
    }
    void RefreshPanel() {
        if (editOb != this || !pblock2) return;
        IParamMap2* map = pblock2->GetMap();
        if (map && map->GetHWnd()) GSGDlgProc::Refresh(map->GetHWnd(), pblock2, this);
    }

    CreateMouseCallBack* GetCreateMouseCallBack() override;
    BOOL OKtoDisplay(TimeValue) override { return TRUE; }
    BOOL HasUVW() override { return TRUE; }
    void SetGenUVW(BOOL) override {}

    // --- geometry
    void BuildMesh(TimeValue t) override;

    // --- file I/O: the last result is stored with the scene so it opens instantly
    IOResult Save(ISave* isave) override;
    IOResult Load(ILoad* iload) override;

    // --- actions (panel buttons / accessor)
    void ForceUpdate(TimeValue t);
    void ApplySceneType(int type, TimeValue t);
    void AlignTo(INode* target, TimeValue t);
    bool MatchSplatSettings(INode* target, TimeValue t);
    bool MatchSplatSettingsScript(INode* target, INode* me);
    void ApplyDisplayMode(int mode);
    void CreateExclusionSplines(TimeValue t);
    INode* FindMyNode();
    std::wstring Status() const { return fitNote_.empty() ? status_ : status_ + L"\r\n" + fitNote_; }

private:
    gsg::Pipeline pipe_;
    gsg::MeshResult result_;
    std::string resultKey_, failedKey_;
    bool hasResult_ = false;
    gsg::PreviewPoints preview_;
    std::string previewKey_;
    std::wstring status_ = L"Pick the Gaussian Splat object.";

    // Aligned to a Gaussian Splat object: its Up Axis, Units and File always win, read live at
    // every build, so the mesh follows the splat even if the panel values are stale.
    SplatInfo Splat(TimeValue t) { return ReadSplatInfo(pblock2->GetINode(pb_align_node, t), t); }
    gsg::Params ReadParams(TimeValue t) {
        gsg::Params p;
        ReadCoreParams(pblock2, t, p);
        const MCHAR* path = pblock2->GetStr(pb_ply_path, t);
        p.ply_path = ToUtf8(path);
        SplatInfo si = Splat(t);
        if (si.ok) {
            p.up_axis = si.coreUp;
            if (si.meters > 0) p.ply_units_to_meters = si.meters;
            if (!si.file.empty()) p.ply_path = ToUtf8(si.file.c_str());
        }
        const int ov = pblock2->GetInt(pb_axis_override, t);
        if (ov >= 1 && ov <= 7) p.up_axis = CoreUpForOverride(ov);
        return p;
    }
    void Evaluate(gsg::Params& p, int display, bool force);
    bool FitUnitsToSplat(gsg::Params& p, bool allowLoad);
    void StorePlyBox(const gsg::SplatCloud& raw, const std::string& path);
    std::string plyBoxFile_;
    bool unitsFitted_ = false;
    Placement GetPlacement(TimeValue t, const gsg::Params& p);
    Point3 ToMax(const double* v, const Placement& pl) const;
    void BuildPlaceholder(const Placement& pl, const gsg::Params& p);
    void BuildGround(const Placement& pl);
    void BuildPreview(const Placement& pl, int display, const gsg::Params& p);
    // bounding box of the raw PLY (PLY units), used to fit the mesh onto the splat object
    bool plyBoxOk_ = false;
    double plyMin_[3] = {0, 0, 0}, plyMax_[3] = {0, 0, 0};
    std::wstring fitNote_;
    double lastUnits_ = 1.0;  // units / up axis used for the last build (status line)
    int lastUp_ = 0;
    bool lastUnitsFitted_ = false;
    void SetStatusFromResult();
};

IObjParam* GSGroundObject::ip = nullptr;
GSGroundObject* GSGroundObject::editOb = nullptr;

void* GSGroundClassDesc::Create(BOOL) { return new GSGroundObject(); }

// ------------------------------------------------------------------ creation: one click places it
class GSGroundCreateCB : public CreateMouseCallBack {
public:
    int proc(ViewExp* vpt, int msg, int point, int flags, IPoint2 m, Matrix3& mat) override {
        if (!vpt || !vpt->IsAlive()) return FALSE;
        if (msg == MOUSE_POINT || msg == MOUSE_MOVE) {
            if (point == 0) {
                mat.SetTrans(vpt->SnapPoint(m, m, nullptr, SNAP_IN_3D));
                if (msg == MOUSE_POINT) return CREATE_STOP;
            }
        } else if (msg == MOUSE_ABORT) {
            return CREATE_ABORT;
        }
        return TRUE;
    }
};
static GSGroundCreateCB theCreateCB;
CreateMouseCallBack* GSGroundObject::GetCreateMouseCallBack() { return &theCreateCB; }

// ------------------------------------------------------------------ evaluation
void GSGroundObject::SetStatusFromResult() {
    std::wstringstream s;
    auto st = [&](const char* k) { auto it = result_.stats.find(k); return it == result_.stats.end() ? 0.0 : it->second; };
    if (result_.is_quad()) s << Thousands(st("quads")) << L" quads, ";
    else s << Thousands(st("faces")) << L" faces, ";
    s << Thousands(st("vertices")) << L" verts\r\n"
      << Thousands(st("ground_points")) << L" of " << Thousands(st("points_after_clean")) << L" points are ground\r\n"
      << (int)st("exclusion_splines") << L" exclusion outlines\r\n"
      << L"Read " << Thousands(st("splats_read")) << L", opacity " << Thousands(st("after_opacity"))
      << L", range " << Thousands(st("after_range")) << L", voxel " << Thousands(st("after_voxel"))
      << L", outliers " << Thousands(st("after_outliers")) << L" (units " << lastUnits_ << (lastUnitsFitted_ ? L" m from splat size" : L" m") << L", up "
      << kUpAxisItems[(std::min)(7, (std::max)(0, lastUp_ + 1))] << L")";
    if (st("filter_relaxed") >= 1)
        s << L"\r\nOpacity/size filter would drop most splats, so it was relaxed.";
    status_ = s.str();
}

void GSGroundObject::StorePlyBox(const gsg::SplatCloud& raw, const std::string& path) {
    for (int k = 0; k < 3; ++k) { plyMin_[k] = 1e300; plyMax_[k] = -1e300; }
    for (size_t i = 0; i < raw.xyz.size(); i += 3)
        for (int k = 0; k < 3; ++k) {
            plyMin_[k] = (std::min)(plyMin_[k], (double)raw.xyz[i + k]);
            plyMax_[k] = (std::max)(plyMax_[k], (double)raw.xyz[i + k]);
        }
    plyBoxOk_ = !raw.xyz.empty();
    plyBoxFile_ = path;
}

// The splat object shows the capture at its true size, so its bounding box tells how many meters one
// PLY unit is, whatever its Units setting says or however that setting is stored. GS Ground's
// thresholds (tolerance, detail, voxel size...) are in meters, so a wrong factor here makes the
// whole capture collapse to a few points (cm vs m) or look like a 1 km city.
bool GSGroundObject::FitUnitsToSplat(gsg::Params& p, bool allowLoad) {
    unitsFitted_ = false;
    INode* n = pblock2->GetINode(pb_align_node);
    Object* o = n && n->GetObjectRef() ? n->GetObjectRef()->FindBaseObject() : nullptr;
    if (!o || !(IsSplatClass(o) || ReadSplatInfo(n, 0).ok)) return false;
    if (plyBoxOk_ && plyBoxFile_.empty()) plyBoxFile_ = p.ply_path;  // box saved with the scene
    if (!plyBoxOk_ || plyBoxFile_ != p.ply_path) {
        if (!allowLoad) return false;
        StorePlyBox(pipe_.load(p), p.ply_path);
        if (!plyBoxOk_) return false;
    }
    Box3 box;
    box.Init();
    o->GetDeformBBox(0, box, nullptr, FALSE);
    if (box.IsEmpty()) return false;
    double bext[3] = {box.pmax.x - box.pmin.x, box.pmax.y - box.pmin.y, box.pmax.z - box.pmin.z};
    double pext[3] = {plyMax_[0] - plyMin_[0], plyMax_[1] - plyMin_[1], plyMax_[2] - plyMin_[2]};
    // the box is rotated to Z-up, so compare sorted extents (rotation-independent)
    std::sort(bext, bext + 3);
    std::sort(pext, pext + 3);
    double r[3];
    int k = 0;
    for (int i = 0; i < 3; ++i)
        if (pext[i] > 1e-9 && bext[i] > 1e-9) r[k++] = bext[i] / pext[i];
    if (k == 0) return false;
    std::sort(r, r + k);
    const double u = r[k / 2] * MetersPerSystemUnit();  // meters per PLY unit
    if (!(u >= 1e-4 && u <= 1000.0)) return false;
    p.ply_units_to_meters = u;
    unitsFitted_ = true;
    return true;
}

void GSGroundObject::Evaluate(gsg::Params& p, int display, bool force) {
    if (p.ply_path.empty()) {
        status_ = L"Pick the Gaussian Splat object.";
        if (INode* n = pblock2->GetINode(pb_align_node)) {
            Object* o = n->GetObjectRef() ? n->GetObjectRef()->FindBaseObject() : nullptr;
            IParamBlock2* b = nullptr;
            ParamID id = 0;
            status_ = std::wstring(n->GetName()) + L" picked, but its File setting couldn't be read (" +
                      std::to_wstring(AllParamBlocks(o).size()) + L" parameter blocks, upAxis " +
                      (FindSplatParam(o, _M("upAxis"), b, id) ? L"found" : L"not found") + L", sourceFile " +
                      (FindSplatParam(o, _M("sourceFile"), b, id) ? L"found" : L"not found") + L").";
        }
        return;
    }
    try { p.validate(); } catch (const std::exception& e) { status_ = ToWide(e.what()); return; }
    const bool autoUpdate = pblock2->GetInt(pb_auto_update) != 0;
    const bool fileThere = gsg::file_exists(p.ply_path);
    if (fileThere) {
        try { FitUnitsToSplat(p, force || autoUpdate); }
        catch (const std::exception& e) { status_ = L"Error: " + ToWide(e.what()); return; }
    }
    auto keys = pipe_.keys(p);

    if (!fileThere) {
        status_ = hasResult_ ? L"PLY not found. Showing the mesh stored in the scene." : L"PLY not found: " + ToWide(p.ply_path);
        return;
    }
    const bool meshCurrent = hasResult_ && resultKey_ == keys[4];
    const bool wantPreview = display != 0;
    const bool previewCurrent = !wantPreview || previewKey_ == keys[2];
    if (meshCurrent && previewCurrent) { if (!wantPreview) SetStatusFromResult(); return; }
    if (!force && (!autoUpdate || failedKey_ == keys[4])) {
        status_ = hasResult_ ? L"Out of date. Press Update." : L"Press Update to build the ground mesh.";
        return;
    }
    // Only the heavy stages get a progress bar (and only on the main thread).
    const bool heavy = !pipe_.cached(p, 2);
    MaxProgress progress(heavy || force);
    pipe_.progress = [&progress](double f, const std::string& m) { return progress(f, m); };
    lastUnits_ = p.ply_units_to_meters;
    lastUnitsFitted_ = unitsFitted_;
    lastUp_ = p.up_axis;
    try {
        if (!meshCurrent) {
            result_ = pipe_.mesh(p);
            resultKey_ = keys[4];
            hasResult_ = true;
            if (const gsg::SplatCloud* raw = pipe_.raw()) StorePlyBox(*raw, p.ply_path);
        }
        if (wantPreview && !previewCurrent) {
            size_t maxPts = (size_t)pblock2->GetInt(pb_preview_points);
            preview_ = pipe_.preview(p, maxPts);
            previewKey_ = keys[2];
        }
        failedKey_.clear();
        SetStatusFromResult();
    } catch (const gsg::Cancelled&) {
        failedKey_ = keys[4];
        status_ = L"Cancelled. Press Update to try again.";
    } catch (const std::bad_alloc&) {
        failedKey_ = keys[4];
        status_ = L"Out of memory. Raise Detail (m) or the voxel size.";
    } catch (const std::exception& e) {
        failedKey_ = keys[4];
        status_ = L"Error: " + ToWide(e.what());
    }
    pipe_.progress = nullptr;
}

static Point3 GsgAxisRotate(const double* v, int axisFix) {
    switch (axisFix) {
        case 1: return Point3(v[0], -v[2], v[1]);   // +Y up -> Z up (+90 deg about X)
        case 2: return Point3(v[0], v[2], -v[1]);   // -Y up -> Z up (-90 deg about X)
        case 3: return Point3(v[0], -v[1], -v[2]);  // -Z up -> Z up (180 deg about X)
        case 4: return Point3(-v[2], v[1], v[0]);   // +X up -> Z up (-90 deg about Y)
        case 5: return Point3(v[2], v[1], -v[0]);   // -X up -> Z up (+90 deg about Y)
        default: return Point3(v[0], v[1], v[2]);
    }
}

Point3 GSGroundObject::ToMax(const double* v, const Placement& pl) const {
    Point3 r = GsgAxisRotate(v, pl.axisFix);
    return Point3(r.x * pl.s + pl.off[0], r.y * pl.s + pl.off[1], r.z * pl.s + pl.off[2]);
}

// Aligned to a Gaussian Splat object: rotation from its Up Axis, then scale and offset fitted so the
// PLY's bounding box lands exactly on the bounding box the splat object itself displays. That makes
// the result independent of how the splat object converts units or recentres the capture.
Placement GSGroundObject::GetPlacement(TimeValue t, const gsg::Params& p) {
    Placement pl;
    fitNote_.clear();
    INode* n = pblock2->GetINode(pb_align_node, t);
    if (!n) {  // world mode: PLY units -> meters -> system units
        pl.s = p.ply_units_to_meters / MetersPerSystemUnit();
        pl.axisFix = pblock2->GetInt(pb_axis_fix, t);
        if (AxisFixForOverride(pblock2->GetInt(pb_axis_override, t)) >= 0)
            pl.axisFix = AxisFixForOverride(pblock2->GetInt(pb_axis_override, t));
        return pl;
    }
    SplatInfo si = ReadSplatInfo(n, t);
    Object* o = n->GetObjectRef() ? n->GetObjectRef()->FindBaseObject() : nullptr;
    if (si.ok) {
        pl.axisFix = si.axisFix;
        pl.s = (si.meters > 0 ? si.meters : p.ply_units_to_meters) / MetersPerSystemUnit();
    } else if (IsSplatClass(o)) {
        // settings were copied into our own parameters through MAXScript when the splat was picked
        pl.axisFix = pblock2->GetInt(pb_axis_fix, t);
        pl.s = p.ply_units_to_meters / MetersPerSystemUnit();
    } else {  // some other object: copy its transform only
        MSTR cls;
        if (o) o->GetClassName(cls);
        fitNote_ = L"Picked object is not a Gaussian Splat (" + std::wstring(cls.data()) + L"), only its transform is used.";
        pl.s = pblock2->GetFloat(pb_node_units_per_ply_unit, t);
        pl.axisFix = pblock2->GetInt(pb_axis_fix, t);
        if (AxisFixForOverride(pblock2->GetInt(pb_axis_override, t)) >= 0)
            pl.axisFix = AxisFixForOverride(pblock2->GetInt(pb_axis_override, t));
        return pl;
    }
    if (AxisFixForOverride(pblock2->GetInt(pb_axis_override, t)) >= 0)
        pl.axisFix = AxisFixForOverride(pblock2->GetInt(pb_axis_override, t));
    if (!o || !plyBoxOk_) return pl;
    Box3 box;
    box.Init();
    o->GetDeformBBox(t, box, nullptr, FALSE);
    if (box.IsEmpty()) { fitNote_ = L"Splat bounding box not available; using its Units."; return pl; }
    double ext[3] = {plyMax_[0] - plyMin_[0], plyMax_[1] - plyMin_[1], plyMax_[2] - plyMin_[2]};
    double ctr[3] = {(plyMax_[0] + plyMin_[0]) / 2, (plyMax_[1] + plyMin_[1]) / 2, (plyMax_[2] + plyMin_[2]) / 2};
    Point3 re = GsgAxisRotate(ext, pl.axisFix), rc = GsgAxisRotate(ctr, pl.axisFix);
    double rext[3] = {std::fabs(re.x), std::fabs(re.y), std::fabs(re.z)};
    double bext[3] = {box.pmax.x - box.pmin.x, box.pmax.y - box.pmin.y, box.pmax.z - box.pmin.z};
    double sc[3];
    int k = 0;
    for (int i = 0; i < 3; ++i)
        if (rext[i] > 1e-9 && bext[i] > 1e-9) sc[k++] = bext[i] / rext[i];
    if (k == 0) return pl;
    std::sort(sc, sc + k);
    double s = sc[k / 2];
    double spread = sc[k - 1] / sc[0];
    if (spread > 1.05) {
        fitNote_ = L"Warning: splat box doesn't match the PLY (axis ratio " + std::to_wstring(spread).substr(0, 4) +
                   L"). Check the splat's Up Axis.";
    }
    pl.s = s;
    Point3 bc = (box.pmin + box.pmax) * 0.5f;
    pl.off[0] = bc.x - s * rc.x;
    pl.off[1] = bc.y - s * rc.y;
    pl.off[2] = bc.z - s * rc.z;
    return pl;
}

void GSGroundObject::BuildPlaceholder(const Placement& pl, const gsg::Params& p) {
    // 1 x 1 m square so the object is visible and selectable before it has data
    float h = (float)(0.5 * pl.s / (p.ply_units_to_meters > 0 ? p.ply_units_to_meters : 1.0));
    mesh.setNumVerts(4);
    mesh.setNumFaces(2);
    mesh.setVert(0, Point3(-h, -h, 0.f));
    mesh.setVert(1, Point3(h, -h, 0.f));
    mesh.setVert(2, Point3(h, h, 0.f));
    mesh.setVert(3, Point3(-h, h, 0.f));
    mesh.faces[0].setVerts(0, 1, 2);
    mesh.faces[1].setVerts(0, 2, 3);
    for (int i = 0; i < 2; ++i) {
        mesh.faces[i].setEdgeVisFlags(1, 1, 0);
        mesh.faces[i].setSmGroup(1);
    }
    mesh.faces[1].setEdgeVisFlags(0, 1, 1);
}

void GSGroundObject::BuildGround(const Placement& pl) {
    const gsg::MeshResult& m = result_;
    const int nv = (int)m.num_verts(), nf = (int)m.num_faces();
    const bool quad = m.is_quad();
    mesh.setNumVerts(nv);
    mesh.setNumFaces(nf);
    for (int i = 0; i < nv; ++i) mesh.setVert(i, ToMax(&m.verts[3 * (size_t)i], pl));
    for (int f = 0; f < nf; ++f) {
        Face& fc = mesh.faces[f];
        fc.setVerts(m.faces[3 * (size_t)f], m.faces[3 * (size_t)f + 1], m.faces[3 * (size_t)f + 2]);
        // quad mode: each triangle's edge 2 is the quad diagonal, hidden so the object shows and
        // converts (Edit Poly / Convert to Editable Poly) as pure quads
        if (quad) fc.setEdgeVisFlags(1, 1, 0);
        else fc.setEdgeVisFlags(1, 1, 1);
        fc.setSmGroup(1);
        fc.setMatID(0);
    }
    // map channels: 0 = splat colour, 1 = planar UVW, 3 = slope mask, 4 = confidence
    mesh.setNumMaps(5, FALSE);
    auto channel = [&](int ch, auto&& value) {
        mesh.setMapSupport(ch, TRUE);
        mesh.setNumMapVerts(ch, nv);
        UVVert* mv = mesh.mapVerts(ch);
        TVFace* mf = mesh.mapFaces(ch);
        for (int i = 0; i < nv; ++i) mv[i] = value(i);
        for (int f = 0; f < nf; ++f) mf[f].setTVerts(m.faces[3 * (size_t)f], m.faces[3 * (size_t)f + 1], m.faces[3 * (size_t)f + 2]);
    };
    channel(0, [&](int i) { return UVVert(m.color[3 * i], m.color[3 * i + 1], m.color[3 * i + 2]); });
    channel(1, [&](int i) { return UVVert(m.uv[2 * i], m.uv[2 * i + 1], 0.f); });
    channel(3, [&](int i) { float s = m.slope_mask[i]; return UVVert(s, s, s); });
    channel(4, [&](int i) { float c = m.confidence[i]; return UVVert(c, c, c); });
}

void GSGroundObject::BuildPreview(const Placement& pl, int display, const gsg::Params& p) {
    // one small triangle per point, coloured green (ground) / red (removed) or by splat colour
    const gsg::PreviewPoints& pv = preview_;
    const int n = (int)pv.ground.size();
    double size = (std::max)(p.voxel_size, 0.02) * 0.6 / (std::max)(p.ply_units_to_meters, 1e-9) * pl.s;
    float sz = (float)size;
    mesh.setNumVerts(3 * n);
    mesh.setNumFaces(n);
    mesh.setNumMaps(1, FALSE);
    mesh.setMapSupport(0, TRUE);
    mesh.setNumMapVerts(0, n);
    UVVert* mv = mesh.mapVerts(0);
    TVFace* mf = mesh.mapFaces(0);
    for (int i = 0; i < n; ++i) {
        Point3 c = ToMax(&pv.xyz[3 * (size_t)i], pl);
        mesh.setVert(3 * i, c + Point3(-sz, -sz, 0.f));
        mesh.setVert(3 * i + 1, c + Point3(sz, -sz, 0.f));
        mesh.setVert(3 * i + 2, c + Point3(0.f, sz, 0.f));
        mesh.faces[i].setVerts(3 * i, 3 * i + 1, 3 * i + 2);
        mesh.faces[i].setEdgeVisFlags(1, 1, 1);
        mesh.faces[i].setSmGroup(1);
        if (display == 2) mv[i] = UVVert(pv.rgb[3 * i], pv.rgb[3 * i + 1], pv.rgb[3 * i + 2]);
        else mv[i] = pv.ground[i] ? UVVert(0.15f, 0.85f, 0.2f) : UVVert(0.9f, 0.15f, 0.1f);
        mf[i].setTVerts(i, i, i);
    }
}

void GSGroundObject::BuildMesh(TimeValue t) {
    ivalid = FOREVER;
    gsg::Params p = ReadParams(t);
    const int display = pblock2->GetInt(pb_display, t);
    Evaluate(p, display, false);
    const Placement pl = GetPlacement(t, p);
    mesh.FreeAll();
    if (display != 0 && !preview_.ground.empty()) BuildPreview(pl, display, p);
    else if (hasResult_) BuildGround(pl);
    else BuildPlaceholder(pl, p);
    mesh.InvalidateGeomCache();
    mesh.InvalidateTopologyCache();
    if (GetCurrentThreadId() == g_mainThread) RefreshPanel();
}

void GSGroundObject::ForceUpdate(TimeValue t) {
    gsg::Params p = ReadParams(t);
    failedKey_.clear();
    Evaluate(p, pblock2->GetInt(pb_display, t), true);
    ivalid.SetEmpty();
    NotifyDependents(FOREVER, PART_ALL, REFMSG_CHANGE);
    if (ip) ip->RedrawViews(t);
    RefreshPanel();
}

// ------------------------------------------------------------------ actions
void GSGroundObject::ApplySceneType(int type, TimeValue t) {
    gsg::Params p;  // "General" = the core defaults
    ReadCoreParams(pblock2, t, p);
    const double units = p.ply_units_to_meters;
    const int up = p.up_axis;
    gsg::Params fresh;
    if (type >= 1 && type <= (int)gsg::builtin_presets().size()) {
        try { fresh.apply_json(gsg::builtin_presets()[type - 1].json); } catch (...) {}
    }
    fresh.ply_units_to_meters = units;  // presets never change the capture's units or up axis
    fresh.up_axis = up;
    WriteCoreParams(pblock2, t, fresh);
}

INode* GSGroundObject::FindMyNode() {
    class Finder : public DependentEnumProc {
    public:
        ReferenceTarget* target = nullptr;
        INode* node = nullptr;
        int proc(ReferenceMaker* rm) override {
            if (rm && rm->SuperClassID() == BASENODE_CLASS_ID) {
                INode* n = static_cast<INode*>(rm);
                Object* o = n->GetObjectRef();
                if (o && o->FindBaseObject() == target) { node = n; return DEP_ENUM_HALT; }
            }
            return DEP_ENUM_CONTINUE;
        }
    } finder;
    finder.target = this;
    DoEnumDependents(&finder);
    return finder.node;
}

// Reads the native 3ds Max 2027 GaussianSplat object's import settings (Up Axis, Units, File) and
// sets GS Ground up the same way, so the ground mesh lands exactly on the displayed splats.
//   upAxis: 0 = +Y, 1 = -Y, 2 = +Z        units: 3ds Max unit types (0 in, 1 ft, 2 mi, 3 mm, 4 cm, 5 m, 6 km)
// Fallback when the splat's parameters aren't reachable from C++: let MAXScript copy them
// ($.sourceFile, $.upAxis, $.units work in the Listener) onto our own parameters.
bool GSGroundObject::MatchSplatSettingsScript(INode* target, INode* me) {
    std::wstring script =
        L"(local s = maxOps.getNodeByHandle " + std::to_wstring(target->GetHandle()) +
        L"; local g = maxOps.getNodeByHandle " + std::to_wstring(me->GetHandle()) +
        L"; if s != undefined and g != undefined and isProperty s #upAxis then ("
        L"local u = s.upAxis + 1; "
        L"if u >= 1 and u <= 3 then (g.up_axis = #(3, 2, 0)[u]; g.axis_fix = #(2, 1, 0)[u]); "
        L"if isProperty s #units then (local k = s.units + 1; "
        L"if k >= 1 and k <= 7 then g.ply_units_to_meters = #(0.0254, 0.3048, 1609.344, 0.001, 0.01, 1.0, 1000.0)[k]); "
        L"if isProperty s #sourceFile and s.sourceFile != undefined and s.sourceFile != \"\" then g.ply_path = s.sourceFile; "
        L"true) else false)";
    return ExecuteMAXScriptScript(script.c_str(), MAXScript::ScriptSource::NonEmbedded, TRUE) != FALSE;
}

bool GSGroundObject::MatchSplatSettings(INode* target, TimeValue t) {
    SplatInfo si = ReadSplatInfo(target, t);
    if (!si.ok) return false;
    // mirror the splat's settings in the panel (the build reads them live from the splat anyway)
    pblock2->SetValue(pb_up_axis, t, si.coreUp);
    pblock2->SetValue(pb_axis_fix, t, si.axisFix);
    if (si.meters > 0) {
        pblock2->SetValue(pb_ply_units_to_meters, t, (float)si.meters);
        pblock2->SetValue(pb_node_units_per_ply_unit, t, (float)(si.meters / MetersPerSystemUnit()));
    }
    const MCHAR* cur = pblock2->GetStr(pb_ply_path, t);
    if (!si.file.empty() && (!cur || _wcsicmp(si.file.c_str(), cur) != 0)) pblock2->SetValue(pb_ply_path, t, si.file.c_str());
    return true;
}

void GSGroundObject::AlignTo(INode* target, TimeValue t) {
    INode* me = FindMyNode();
    if (!me || !target || target == me) return;
    const bool gotAll = MatchSplatSettings(target, t) && !ReadSplatInfo(target, t).file.empty();
    if (!gotAll) MatchSplatSettingsScript(target, me);
    // inherit the splat's position and rotation
    // object TM (not node TM) so a moved pivot on the splat doesn't shift the ground
    me->SetNodeTM(t, target->GetObjectTM(t));
    ivalid.SetEmpty();
    if (ip) ip->RedrawViews(t);
}

void GSGroundObject::ApplyDisplayMode(int mode) {
    if (INode* me = FindMyNode()) {
        me->SetCVertMode(mode != 0 ? TRUE : FALSE);
        me->SetShadeCVerts(FALSE);
    }
}

void GSGroundObject::CreateExclusionSplines(TimeValue t) {
    if (!hasResult_ || result_.exclusion.empty()) {
        status_ = hasResult_ ? L"No obstacles found, so there are no exclusion outlines." : L"Build the ground mesh first.";
        RefreshPanel();
        return;
    }
    INode* me = FindMyNode();
    Interface* core = GetCOREInterface();
    gsg::Params p = ReadParams(t);
    const Placement pl = GetPlacement(t, p);
    SplineShape* ss = static_cast<SplineShape*>(core->CreateInstance(SHAPE_CLASS_ID, Class_ID(SPLINESHAPE_CLASS_ID, 0)));
    if (!ss) return;
    for (const auto& loop : result_.exclusion) {
        Spline3D* sp = ss->shape.NewSpline();
        for (size_t i = 0; i + 2 < loop.size(); i += 3) {
            Point3 q = ToMax(&loop[i], pl);
            SplineKnot knot(KTYPE_CORNER, LTYPE_LINE, q, q, q);
            sp->AddKnot(knot);
        }
        sp->SetClosed();
        sp->ComputeBezPoints();
    }
    ss->shape.UpdateSels();
    ss->shape.InvalidateGeomCache();
    theHold.Begin();
    INode* n = core->CreateObjectNode(ss);
    MSTR name = me ? MSTR(me->GetName()) + _M("_Exclusion") : MSTR(_M("GS_Ground_Exclusion"));
    core->MakeNameUnique(name);
    n->SetName(name);
    if (me) n->SetNodeTM(t, me->GetNodeTM(t));
    n->SetWireColor(RGB(230, 120, 40));
    theHold.Accept(_M("Create exclusion splines"));
    status_ = std::to_wstring(result_.exclusion.size()) + L" exclusion outlines created as " + std::wstring(name.data());
    RefreshPanel();
    core->RedrawViews(t);
}

void GSGAccessor::Set(PB2Value& v, ReferenceMaker* owner, ParamID id, int, TimeValue t) {
    auto* obj = static_cast<GSGroundObject*>(owner);
    if (!obj) return;
    switch (id) {
        case pb_scene_type: obj->ApplySceneType(v.i, t); break;
        case pb_align_node: obj->AlignTo(static_cast<INode*>(v.r), t); break;
        case pb_display: obj->ApplyDisplayMode(v.i); break;
        default: break;
    }
}

// ------------------------------------------------------------------ save / load
enum { CHUNK_RESULT = 0x4710 };
static const uint32_t kResultVersion = 3;  // 2 adds quads, 3 adds the PLY bounding box

namespace {
struct Blob {
    std::vector<char> b;
    template <class T> void pod(const T& v) { const char* p = (const char*)&v; b.insert(b.end(), p, p + sizeof(T)); }
    template <class T> void vec(const std::vector<T>& v) {
        pod((uint64_t)v.size());
        const char* p = (const char*)v.data();
        b.insert(b.end(), p, p + v.size() * sizeof(T));
    }
    void str(const std::string& s) { pod((uint64_t)s.size()); b.insert(b.end(), s.begin(), s.end()); }
};
struct Reader {
    const char* p;
    const char* e;
    template <class T> bool pod(T& v) { if (e - p < (ptrdiff_t)sizeof(T)) return false; memcpy(&v, p, sizeof(T)); p += sizeof(T); return true; }
    template <class T> bool vec(std::vector<T>& v) {
        uint64_t n;
        if (!pod(n) || (uint64_t)(e - p) < n * sizeof(T)) return false;
        v.resize((size_t)n);
        memcpy(v.data(), p, (size_t)n * sizeof(T));
        p += n * sizeof(T);
        return true;
    }
    bool str(std::string& s) {
        uint64_t n;
        if (!pod(n) || (uint64_t)(e - p) < n) return false;
        s.assign(p, (size_t)n);
        p += n;
        return true;
    }
};
}  // namespace

IOResult GSGroundObject::Save(ISave* isave) {
    if (!hasResult_) return IO_OK;
    Blob b;
    b.pod(kResultVersion);
    b.str(resultKey_);
    b.vec(result_.verts); b.vec(result_.faces); b.vec(result_.color);
    b.vec(result_.slope_mask); b.vec(result_.confidence); b.vec(result_.uv);
    b.pod((uint64_t)result_.exclusion.size());
    for (auto& s : result_.exclusion) b.vec(s);
    b.pod((uint64_t)result_.stats.size());
    for (auto& kv : result_.stats) { b.str(kv.first); b.pod(kv.second); }
    b.vec(result_.quads);
    b.pod((uint8_t)(plyBoxOk_ ? 1 : 0));
    for (int k = 0; k < 3; ++k) { b.pod(plyMin_[k]); b.pod(plyMax_[k]); }
    ULONG nb = 0;
    isave->BeginChunk(CHUNK_RESULT);
    IOResult r = isave->Write(b.b.data(), (ULONG)b.b.size(), &nb);
    isave->EndChunk();
    return r;
}

IOResult GSGroundObject::Load(ILoad* iload) {
    IOResult res;
    while (IO_OK == (res = iload->OpenChunk())) {
        if (iload->CurChunkID() == CHUNK_RESULT) {
            std::vector<char> buf((size_t)iload->CurChunkLength());
            ULONG nb = 0;
            if (!buf.empty() && iload->Read(buf.data(), (ULONG)buf.size(), &nb) == IO_OK) {
                Reader r{buf.data(), buf.data() + nb};
                uint32_t ver = 0;
                gsg::MeshResult m;
                std::string key;
                bool ok = r.pod(ver) && (ver >= 1 && ver <= 3) && r.str(key) && r.vec(m.verts) && r.vec(m.faces) &&
                          r.vec(m.color) && r.vec(m.slope_mask) && r.vec(m.confidence) && r.vec(m.uv);
                uint64_t ne = 0, ns = 0;
                ok = ok && r.pod(ne);
                for (uint64_t i = 0; ok && i < ne; ++i) { m.exclusion.emplace_back(); ok = r.vec(m.exclusion.back()); }
                ok = ok && r.pod(ns);
                for (uint64_t i = 0; ok && i < ns; ++i) {
                    std::string k;
                    double v;
                    ok = r.str(k) && r.pod(v);
                    if (ok) m.stats[k] = v;
                }
                if (ok && ver >= 2) ok = r.vec(m.quads);
                if (ok && ver >= 3) {
                    uint8_t boxOk = 0;
                    ok = r.pod(boxOk);
                    for (int k = 0; ok && k < 3; ++k) ok = r.pod(plyMin_[k]) && r.pod(plyMax_[k]);
                    plyBoxOk_ = ok && boxOk;
                }
                if (ok) { result_ = std::move(m); resultKey_ = key; hasResult_ = true; }
            }
        }
        iload->CloseChunk();
        if (res != IO_OK) return res;
    }
    return IO_OK;
}

// ------------------------------------------------------------------ panel
void GSGDlgProc::Refresh(HWND hWnd, IParamBlock2* pb, GSGroundObject* obj) {
    SendDlgItemMessage(hWnd, IDC_SCENE_TYPE, CB_SETCURSEL, pb->GetInt(pb_scene_type), 0);
    SendDlgItemMessage(hWnd, IDC_UP_AXIS, CB_SETCURSEL, pb->GetInt(pb_axis_override), 0);
    SendDlgItemMessage(hWnd, IDC_DISPLAY, CB_SETCURSEL, pb->GetInt(pb_display), 0);
    if (obj) SetDlgItemText(hWnd, IDC_STATUS, obj->Status().c_str());
}

static void FillCombo(HWND hWnd, int id, const MCHAR* const* items, int n) {
    SendDlgItemMessage(hWnd, id, CB_RESETCONTENT, 0, 0);
    for (int i = 0; i < n; ++i) SendDlgItemMessage(hWnd, id, CB_ADDSTRING, 0, (LPARAM)items[i]);
}

static void SetParamUndoable(IParamBlock2* pb, ParamID id, TimeValue t, int v, const MCHAR* what) {
    theHold.Begin();
    pb->SetValue(id, t, v);
    theHold.Accept(what);
}

INT_PTR GSGDlgProc::DlgProc(TimeValue t, IParamMap2* map, HWND hWnd, UINT msg, WPARAM wParam, LPARAM) {
    IParamBlock2* pb = map->GetParamBlock();
    auto* obj = pb ? static_cast<GSGroundObject*>(pb->GetOwner()) : nullptr;
    switch (msg) {
        case WM_INITDIALOG:
            FillCombo(hWnd, IDC_SCENE_TYPE, kSceneTypes, 4);
            FillCombo(hWnd, IDC_DISPLAY, kDisplay, 3);
            FillCombo(hWnd, IDC_UP_AXIS, kUpAxisItems, 8);
            Refresh(hWnd, pb, obj);
            return TRUE;
        case WM_COMMAND: {
            const int id = LOWORD(wParam), code = HIWORD(wParam);
            if (code == CBN_SELCHANGE) {
                int sel = (int)SendDlgItemMessage(hWnd, id, CB_GETCURSEL, 0, 0);
                if (sel < 0) return TRUE;
                if (id == IDC_SCENE_TYPE) SetParamUndoable(pb, pb_scene_type, t, sel, _M("GS Ground scene type"));
                else if (id == IDC_DISPLAY) SetParamUndoable(pb, pb_display, t, sel, _M("GS Ground display"));
                else if (id == IDC_UP_AXIS) SetParamUndoable(pb, pb_axis_override, t, sel, _M("GS Ground up axis"));
                if (GetCOREInterface()) GetCOREInterface()->RedrawViews(t);
                return TRUE;
            }
            if (code != BN_CLICKED || !obj) break;
            if (id == IDC_UPDATE) { obj->ForceUpdate(t); return TRUE; }
            if (id == IDC_REALIGN) {
                theHold.Begin();
                obj->AlignTo(pb->GetINode(pb_align_node, t), t);
                theHold.Accept(_M("GS Ground re-align"));
                obj->ForceUpdate(t);
                return TRUE;
            }
            if (id == IDC_EXCLUSION) { obj->CreateExclusionSplines(t); return TRUE; }
            break;
        }
        default: break;
    }
    return FALSE;
}

// ------------------------------------------------------------------ DLL entry points
BOOL WINAPI DllMain(HINSTANCE hinstDLL, ULONG fdwReason, LPVOID) {
    if (fdwReason == DLL_PROCESS_ATTACH) {
        hInstance = hinstDLL;
        g_mainThread = GetCurrentThreadId();
        DisableThreadLibraryCalls(hinstDLL);
    }
    return TRUE;
}

extern "C" {
__declspec(dllexport) const MCHAR* LibDescription() { return GetString(IDS_LIBDESC); }
__declspec(dllexport) int LibNumberClasses() { return 1; }
__declspec(dllexport) ClassDesc* LibClassDesc(int i) { return i == 0 ? &gsgDesc : nullptr; }
__declspec(dllexport) ULONG LibVersion() { return VERSION_3DSMAX; }
__declspec(dllexport) int LibInitialize() { return TRUE; }
__declspec(dllexport) int LibShutdown() { return TRUE; }
__declspec(dllexport) ULONG CanAutoDefer() { return 0; }
}
