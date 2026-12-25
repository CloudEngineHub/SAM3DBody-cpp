// foot_lock.cpp — see foot_lock.h.
//
//  1. FK every frame; the support point of a foot is its ball (toe joint), which
//     stays put from foot-flat until toe-off, unlike the ankle.
//  2. Root drift: a planted foot should not move, so whatever motion the support
//     feet share is an error of the (monocular) root translation.  Solve for the
//     smooth root offset that cancels it, re-weighting the feet by how still they
//     are after the correction (iteratively re-weighted least squares).
//  3. Detect contacts on the corrected motion, with hysteresis.
//  4. Pin the ball of each planted foot with 2-bone leg IK, keeping the foot's own
//     world orientation.  Locks are eased in and out while the foot is in the air,
//     so a planted foot is locked for the whole contact.

#include "foot_lock.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <initializer_list>
#include <utility>
#include <vector>

// After the standard headers: mathLibrary.h defines a vector() macro.
extern "C" {
#include "bvh_loader.h"
#include "calculate/bvh_transform.h"
}

namespace {

struct V3 { double x = 0, y = 0, z = 0; };
inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator*(V3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline double dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline double len(V3 a) { return std::sqrt(dot(a, a)); }
inline double len_xz(V3 a) { return std::sqrt(a.x * a.x + a.z * a.z); }
inline V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline V3 unit(V3 a) { double n = len(a); return n > 1e-12 ? a * (1.0 / n) : V3{}; }

using M3 = std::array<double, 9>;   // row-major
M3 mul(const M3& a, const M3& b)
{
    M3 o{};
    for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c)
        for (int k = 0; k < 3; ++k) o[r*3+c] += a[r*3+k] * b[k*3+c];
    return o;
}
M3 transpose(const M3& m) { return {m[0],m[3],m[6], m[1],m[4],m[7], m[2],m[5],m[8]}; }
V3 apply(const M3& m, V3 v)
{
    return {m[0]*v.x + m[1]*v.y + m[2]*v.z, m[3]*v.x + m[4]*v.y + m[5]*v.z, m[6]*v.x + m[7]*v.y + m[8]*v.z};
}
// Shortest rotation taking direction a to direction b.
M3 arc(V3 a, V3 b)
{
    a = unit(a); b = unit(b);
    const double c = dot(a, b);
    if (c < -0.999999)      // opposite: half a turn about any perpendicular axis
    {
        V3 n = unit(std::fabs(a.x) < 0.9 ? cross(a, {1,0,0}) : cross(a, {0,1,0}));
        return {2*n.x*n.x-1, 2*n.x*n.y, 2*n.x*n.z,  2*n.x*n.y, 2*n.y*n.y-1, 2*n.y*n.z,
                2*n.x*n.z, 2*n.y*n.z, 2*n.z*n.z-1};
    }
    const V3 v = cross(a, b);
    const double k = 1.0 / (1.0 + c);
    return {c + k*v.x*v.x,   k*v.x*v.y - v.z, k*v.x*v.z + v.y,
            k*v.x*v.y + v.z, c + k*v.y*v.y,   k*v.y*v.z - v.x,
            k*v.x*v.z - v.y, k*v.y*v.z + v.x, c + k*v.z*v.z};
}

double median(std::vector<double> v)
{
    if (v.empty()) return 0;
    std::nth_element(v.begin(), v.begin() + v.size()/2, v.end());
    return v[v.size()/2];
}
double smoothstep(double t) { t = std::min(1.0, std::max(0.0, t)); return t*t*(3 - 2*t); }

int find_joint(const BVH_MotionCapture* mc, std::initializer_list<const char*> names)
{
    for (const char* n : names)
        for (unsigned int j = 0; j < mc->jointHierarchySize; ++j)
            if (!std::strcmp(mc->jointHierarchy[j].jointName, n)) return (int)j;
    return -1;
}

// Axes (0=X 1=Y 2=Z) in declared channel order; false for non-Euler joints.
bool euler_axes(char order, int ax[3])
{
    switch (order)
    {
        case BVH_ROTATION_ORDER_XYZ: ax[0]=0; ax[1]=1; ax[2]=2; return true;
        case BVH_ROTATION_ORDER_XZY: ax[0]=0; ax[1]=2; ax[2]=1; return true;
        case BVH_ROTATION_ORDER_YXZ: ax[0]=1; ax[1]=0; ax[2]=2; return true;
        case BVH_ROTATION_ORDER_YZX: ax[0]=1; ax[1]=2; ax[2]=0; return true;
        case BVH_ROTATION_ORDER_ZXY: ax[0]=2; ax[1]=0; ax[2]=1; return true;
        case BVH_ROTATION_ORDER_ZYX: ax[0]=2; ax[1]=1; ax[2]=0; return true;
        default: return false;
    }
}

unsigned int channel(BVH_MotionCapture* mc, int joint, unsigned int type)
{
    return bvh_resolveFrameAndJointAndChannelToMotionID(mc, (BVHJointID)joint, 0, type);
}

// Write a local rotation into the joint's Euler channels, picking the equivalent
// triple closest to what is there so the curves stay continuous.
void write_rotation(BVH_MotionCapture* mc, float* row, int joint, const M3& m)
{
    static const unsigned int TYPE[3] = {BVH_ROTATION_X, BVH_ROTATION_Y, BVH_ROTATION_Z};
    int a[3];
    if (!euler_axes(mc->jointHierarchy[joint].channelRotationOrder, a)) return;
    const int i = a[0], j = a[1], k = a[2];
    const double e = ((i + 1) % 3 == j) ? 1.0 : -1.0;       // parity of the order
    const double D = 180.0 / M_PI;
    const double s = std::min(1.0, std::max(-1.0, e * m[i*3+k]));
    double ang[3];
    ang[1] = std::asin(s) * D;
    if (std::fabs(s) < 0.999999)
    {
        ang[0] = std::atan2(-e * m[j*3+k], m[k*3+k]) * D;
        ang[2] = std::atan2(-e * m[i*3+j], m[i*3+i]) * D;
    }
    else { ang[0] = std::atan2(e * m[k*3+j], m[j*3+j]) * D; ang[2] = 0; }

    unsigned int id[3];
    double was[3];
    for (int n = 0; n < 3; ++n) { id[n] = channel(mc, joint, TYPE[a[n]]); was[n] = row[id[n]]; }
    double best[3] = {0,0,0}, best_cost = 1e30;
    for (int alt = 0; alt < 2; ++alt)
    {
        double c[3] = {ang[0] + 180.0*alt, alt ? 180.0 - ang[1] : ang[1], ang[2] + 180.0*alt}, cost = 0;
        for (int n = 0; n < 3; ++n)
        {
            c[n] += 360.0 * std::round((was[n] - c[n]) / 360.0);
            cost += std::fabs(was[n] - c[n]);
        }
        if (cost < best_cost) { best_cost = cost; std::copy(c, c+3, best); }
    }
    for (int n = 0; n < 3; ++n) row[id[n]] = (float)best[n];
}

// Symmetric positive-definite system with two off-diagonals, solved in place by LDL^T.
struct Penta
{
    std::vector<double> d, e, f, b;     // diagonal, 1st and 2nd off-diagonal, rhs → solution
    explicit Penta(int n) : d(n,0), e(n,0), f(n,0), b(n,0) {}
    // weight * (x[i+1] - x[i] - target)^2
    void edge(int i, double w, double target)
    {
        d[i] += w; d[i+1] += w; e[i] -= w; b[i] -= w*target; b[i+1] += w*target;
    }
    // weight * (x[i] - 2 x[i+1] + x[i+2])^2
    void bend(int i, double w)
    {
        d[i] += w; d[i+1] += 4*w; d[i+2] += w; e[i] -= 2*w; e[i+1] -= 2*w; f[i] += w;
    }
    void solve()
    {
        const int n = (int)d.size();
        std::vector<double> l1(n,0), l2(n,0);
        for (int i = 0; i < n; ++i)
        {
            if (i >= 1) d[i] -= l1[i-1]*l1[i-1]*d[i-1];
            if (i >= 2) d[i] -= l2[i-2]*l2[i-2]*d[i-2];
            double off = e[i];
            if (i >= 1) off -= l1[i-1]*d[i-1]*l2[i-1];
            l1[i] = off / d[i];
            l2[i] = f[i] / d[i];
        }
        for (int i = 0; i < n; ++i)
        {
            if (i >= 1) b[i] -= l1[i-1]*b[i-1];
            if (i >= 2) b[i] -= l2[i-2]*b[i-2];
        }
        for (int i = 0; i < n; ++i) b[i] /= d[i];
        for (int i = n-1; i >= 0; --i)
        {
            if (i+1 < n) b[i] -= l1[i]*b[i+1];
            if (i+2 < n) b[i] -= l2[i]*b[i+2];
        }
    }
};

struct Joint { V3 p; M3 r; };
struct Leg   { int hip, knee, ankle, toe; };
struct Frame { V3 root; Joint hip[2], knee[2], ankle[2], hip_parent[2]; V3 ball[2]; };

// Longest hip-to-ankle distance the IK will use (just short of a locked knee).
double reach(const Frame& fk, int s)
{
    return 0.9995 * (len(fk.knee[s].p - fk.hip[s].p) + len(fk.ankle[s].p - fk.knee[s].p));
}

// Re-aim one leg so its ankle moves by c; false if the target was out of reach.
bool solve_leg(BVH_MotionCapture* mc, const Leg& leg, float* row, const Frame& fk, int s, V3 c)
{
    const Joint &H = fk.hip[s], &K = fk.knee[s], &A = fk.ankle[s];
    const V3 v1 = K.p - H.p, v2 = A.p - K.p;
    const double L1 = len(v1), L2 = len(v2);
    if (L1 < 1e-3 || L2 < 1e-3) return true;
    const V3 d = A.p + c - H.p;
    const double want = len(d);
    const double dist = std::min(std::max(want, std::fabs(L1-L2) + 1e-3), std::max(reach(fk, s), len(A.p - H.p)));
    const V3 u = unit(d);
    // Bend the knee the way it already bends; a straight leg bends toward the toes.
    V3 e = v1 + unit(fk.ball[s] - A.p) * 0.5;
    e = unit(e - u * dot(e, u));
    const double along = (dist*dist + L1*L1 - L2*L2) / (2*dist);
    const double side  = std::sqrt(std::max(0.0, L1*L1 - along*along));
    const V3 k1 = u * along + e * side;             // hip → new knee
    const M3 dh = arc(v1, k1);
    const M3 dk = arc(apply(dh, v2), u * dist - k1);
    const M3 hip = mul(dh, H.r), knee = mul(dk, mul(dh, K.r));
    write_rotation(mc, row, leg.hip,   mul(transpose(fk.hip_parent[s].r), hip));
    write_rotation(mc, row, leg.knee,  mul(transpose(hip), knee));
    write_rotation(mc, row, leg.ankle, mul(transpose(knee), A.r));   // foot keeps its world pose
    return want <= dist + 0.1;
}

// The leg joints and root channels of a template, plus FK of one motion row.
struct Rig
{
    BVH_MotionCapture* mc = nullptr;
    Leg legs[2];
    int root = 0;
    unsigned int pos[3] = {0, 0, 0};       // root X/Y/Z channel offsets within a row
    BVH_Transform xf;
    bool allocated = false;

    Rig() { std::memset(&xf, 0, sizeof(xf)); }
    ~Rig() { if (allocated) bvh_freeTransform(&xf); }
    Rig(const Rig&) = delete;
    Rig& operator=(const Rig&) = delete;

    // nullptr on success, otherwise the reason this template cannot be used.
    // The loader resolves channels only while mc->numberOfFrames > 0.
    const char* init(BVH_MotionCapture* mc_)
    {
        mc = mc_;
        legs[0] = { find_joint(mc, {"lThigh","mixamorig:LeftUpLeg","LeftUpLeg"}),
                    find_joint(mc, {"lShin","mixamorig:LeftLeg","LeftLeg"}),
                    find_joint(mc, {"lFoot","mixamorig:LeftFoot","LeftFoot"}),
                    find_joint(mc, {"toe3-1.L","mixamorig:LeftToeBase","LeftToeBase","LeftToe"}) };
        legs[1] = { find_joint(mc, {"rThigh","mixamorig:RightUpLeg","RightUpLeg"}),
                    find_joint(mc, {"rShin","mixamorig:RightLeg","RightLeg"}),
                    find_joint(mc, {"rFoot","mixamorig:RightFoot","RightFoot"}),
                    find_joint(mc, {"toe3-1.R","mixamorig:RightToeBase","RightToeBase","RightToe"}) };
        for (const Leg& L : legs)
        {
            if (L.hip < 0 || L.knee < 0 || L.ankle < 0) return "leg joints not recognised in this template";
            if ((int)mc->jointHierarchy[L.knee].parentJoint != L.hip ||
                (int)mc->jointHierarchy[L.ankle].parentJoint != L.knee) return "unexpected leg hierarchy";
            int ax[3];
            for (int j : {L.hip, L.knee, L.ankle})
                if (!euler_axes(mc->jointHierarchy[j].channelRotationOrder, ax)) return "leg joints have no Euler channels";
        }
        root = (int)mc->rootJointID;
        if (!mc->jointHierarchy[root].hasPositionalChannels) return "root has no position channels";
        pos[0] = channel(mc, root, BVH_POSITION_X);
        pos[1] = channel(mc, root, BVH_POSITION_Y);
        pos[2] = channel(mc, root, BVH_POSITION_Z);
        allocated = bvh_allocateTransform(mc, &xf) != 0;
        return allocated ? nullptr : "out of memory";
    }

    Joint joint(int j) const
    {
        const float* m = xf.joint[j].chainTransformation.m;
        Joint o;
        o.p = {m[3], m[7], m[11]};
        o.r = {m[0],m[1],m[2], m[4],m[5],m[6], m[8],m[9],m[10]};
        return o;
    }
    Frame fk(float* row)
    {
        bvh_loadTransformForMotionBuffer(mc, row, &xf, 0);
        Frame f;
        f.root = joint(root).p;
        for (int s = 0; s < 2; ++s)
        {
            f.hip[s]        = joint(legs[s].hip);
            f.knee[s]       = joint(legs[s].knee);
            f.ankle[s]      = joint(legs[s].ankle);
            f.hip_parent[s] = joint((int)mc->jointHierarchy[legs[s].hip].parentJoint);
            f.ball[s]       = legs[s].toe >= 0 ? joint(legs[s].toe).p : f.ankle[s].p;
        }
        return f;
    }
    void move_root(float* row, V3 d) const
    {
        row[pos[0]] += (float)d.x; row[pos[1]] += (float)d.y; row[pos[2]] += (float)d.z;
    }
};

struct Run   { int a, b; V3 anchor; };         // [a, b)

struct Solver
{
    const FootLockOptions& opt;
    double fps;
    std::vector<Frame> fk;          // this segment
    int n;
    std::vector<V3> root;           // offset added to the root
    std::vector<char> on[2];
    std::vector<Run> runs[2];
    double floor = 0;

    Solver(const FootLockOptions& opt_, double fps_, std::vector<Frame> fk_)
        : opt(opt_), fps(fps_), fk(std::move(fk_)), n((int)fk.size()), root(n) {}

    V3 ball(int f, int s) const { return fk[f].ball[s] + root[f]; }

    double speed(int f, int s) const
    {
        const int w = std::max(1, (int)std::lround(fps / 30.0));
        const int a = std::max(0, f - w), b = std::min(n - 1, f + w);
        return len(ball(b, s) - ball(a, s)) * fps / std::max(1, b - a);
    }

    // Height of each support point above the lowest one within half a second.
    std::vector<double> clearance(int s) const
    {
        const int w = std::max(1, (int)std::lround(fps * 0.5));
        std::vector<double> h(n);
        for (int f = 0; f < n; ++f)
        {
            double lo = 1e30;
            for (int k = std::max(0, f-w); k <= std::min(n-1, f+w); ++k)
                lo = std::min(lo, std::min(ball(k,0).y, ball(k,1).y));
            h[f] = ball(f, s).y - lo;
        }
        return h;
    }

    void solve_root_drift()
    {
        const double v0 = 1.5 * opt.enter_speed;
        const double leak = 1.0 / (opt.drift_tau_s * opt.drift_tau_s);
        const double bend = 0.03 * 0.03 * fps * fps;
        for (int it = 0; it < 6; ++it)
        {
            std::vector<double> h[2] = {clearance(0), clearance(1)}, w[2];
            for (int s = 0; s < 2; ++s)
            {
                w[s].assign(n, 0);
                for (int f = 0; f < n; ++f)
                {
                    const double q = speed(f, s) / v0;
                    w[s][f] = (1 - smoothstep((h[s][f] - 0.5*opt.height_band) / opt.height_band))
                            / ((1 + q*q) * (1 + q*q));
                }
            }
            Penta x(n), z(n);
            for (Penta* p : {&x, &z})
            {
                for (int i = 0; i < n; ++i) p->d[i] += leak / (fps*fps);
                for (int i = 0; i + 1 < n; ++i) p->edge(i, 0.01, 0);
                for (int i = 0; i + 2 < n; ++i) p->bend(i, bend);
            }
            for (int s = 0; s < 2; ++s)
                for (int i = 0; i + 1 < n; ++i)
                {
                    const double wi = std::min(w[s][i], w[s][i+1]);
                    const V3 d = fk[i+1].ball[s] - fk[i].ball[s];
                    x.edge(i, wi, -d.x);
                    z.edge(i, wi, -d.z);
                }
            x.solve(); z.solve();
            for (int f = 0; f < n; ++f) { root[f].x = x.b[f]; root[f].z = z.b[f]; }
        }
    }

    void detect_contacts()
    {
        const int shortest = std::max(2, (int)std::lround(opt.min_contact_s * fps));
        const int ease = std::max(1, (int)std::lround(opt.blend_s * fps));
        for (int s = 0; s < 2; ++s)
        {
            const std::vector<double> h = clearance(s);
            std::vector<double> v(n);
            for (int f = 0; f < n; ++f) v[f] = speed(f, s);
            on[s].assign(n, 0);
            for (int f = 0; f < n; )
            {
                auto holds = [&](int k) { return v[k] < opt.hold_speed && h[k] < opt.height_band; };
                if (!holds(f)) { ++f; continue; }
                int g = f; bool seed = false;
                while (g < n && holds(g)) { seed |= v[g] < opt.enter_speed; ++g; }
                if (seed && g - f >= shortest) std::fill(on[s].begin()+f, on[s].begin()+g, 1);
                f = g;
            }
            // Close a brief dropout if the foot did not go anywhere.
            for (int f = 1; f < n; )
            {
                if (on[s][f] || !on[s][f-1]) { ++f; continue; }
                int g = f; while (g < n && !on[s][g]) ++g;
                if (g < n && g - f < shortest && len(ball(g,s) - ball(f-1,s)) < 0.5*opt.split_cm)
                    std::fill(on[s].begin()+f, on[s].begin()+g, 1);
                f = g;
            }
            // Contacts that travel are re-anchored, sliding over `ease` frames.
            runs[s].clear();
            for (int f = 0; f < n; )
            {
                if (!on[s][f]) { ++f; continue; }
                int g = f; V3 sum;
                while (g < n && on[s][g])
                {
                    if (g > f && len_xz(ball(g,s) - sum * (1.0/(g-f))) > opt.split_cm) break;
                    sum = sum + ball(g,s); ++g;
                }
                const bool split = g < n && on[s][g];
                if (g - f >= shortest) runs[s].push_back({f, g, {}});
                else std::fill(on[s].begin()+f, on[s].begin()+g, 0);
                if (split) for (int k = 0; k < ease && g < n && on[s][g]; ++k) on[s][g++] = 0;
                f = g;
            }
        }
    }

    // One floor for all contacts: move the root vertically, smoothly, between them.
    void level_root()
    {
        std::vector<double> ys;
        for (int s = 0; s < 2; ++s) for (int f = 0; f < n; ++f) if (on[s][f]) ys.push_back(ball(f,s).y);
        floor = median(ys);
        if (!opt.level) return;
        Penta y(n);
        const double bend = 0.03 * 0.03 * fps * fps;
        for (int i = 0; i < n; ++i) y.d[i] += 1e-6;
        for (int i = 0; i + 1 < n; ++i) y.edge(i, 0.05, 0);
        for (int i = 0; i + 2 < n; ++i) y.bend(i, bend);
        for (int s = 0; s < 2; ++s) for (int f = 0; f < n; ++f) if (on[s][f])
        {
            y.d[f] += 0.5; y.b[f] += 0.5 * (floor - fk[f].ball[s].y);
        }
        y.solve();
        for (int f = 0; f < n; ++f) root[f].y = y.b[f];
    }

    void place_anchors()
    {
        for (int s = 0; s < 2; ++s) for (Run& r : runs[s])
        {
            std::vector<double> x, y, z;
            for (int f = r.a; f < r.b; ++f) { V3 p = ball(f,s); x.push_back(p.x); y.push_back(p.y); z.push_back(p.z); }
            r.anchor = {median(x), opt.level ? floor : median(y), median(z)};
        }
    }

    // A pinned foot can be further away than the leg is long: lower the pelvis a little.
    void lower_pelvis()
    {
        std::vector<double> need(n, 0);
        for (int s = 0; s < 2; ++s) for (const Run& r : runs[s]) for (int f = r.a; f < r.b; ++f)
        {
            const V3 d = fk[f].hip[s].p + root[f] - (r.anchor + fk[f].ankle[s].p - fk[f].ball[s]);
            const double L = reach(fk[f], s), h = len_xz(d);
            if (len(d) > L && h < L) need[f] = std::max(need[f], std::min(5.0, d.y - std::sqrt(L*L - h*h)));
        }
        const int w = std::max(1, (int)std::lround(0.1 * fps));
        std::vector<double> top(n), low(n);
        for (int f = 0; f < n; ++f)
            for (int k = std::max(0,f-w); k <= std::min(n-1,f+w); ++k) top[f] = std::max(top[f], need[k]);
        for (int f = 0; f < n; ++f)
        {
            double sum = 0;
            for (int k = f-w; k <= f+w; ++k) sum += top[std::min(n-1, std::max(0,k))];
            low[f] = sum / (2*w + 1);
        }
        for (int f = 0; f < n; ++f) root[f].y -= low[f];
    }

    // Per-frame displacement of the foot relative to the corrected root.
    std::vector<V3> foot_correction(int s) const
    {
        const int ease = std::max(1, (int)std::lround(opt.blend_s * fps));
        std::vector<V3> c(n);
        const std::vector<Run>& R = runs[s];
        for (const Run& r : R) for (int f = r.a; f < r.b; ++f) c[f] = r.anchor - ball(f,s);
        for (size_t i = 0; i <= R.size(); ++i)      // the gap before run i
        {
            const int a = i ? R[i-1].b - 1 : -1, b = i < R.size() ? R[i].a : n;
            for (int f = a + 1; f < b; ++f)
            {
                const double L = (a >= 0 && b < n) ? std::min(ease + 1, b - a) : ease + 1;
                if (a >= 0) c[f] = c[f] + c[a] * (1 - smoothstep((f - a) / L));
                if (b < n)  c[f] = c[f] + c[b] * (1 - smoothstep((b - f) / L));
                if (opt.level && !R.empty()) c[f].y = std::max(c[f].y, floor - ball(f,s).y);
            }
        }
        return c;
    }
};

} // namespace

FootLockReport foot_lock(BVH_MotionCapture* mc, float* motion, int frames,
                         float frame_time, const FootLockOptions& opt)
{
    FootLockReport rep;
    auto fail = [&](const char* why) { rep.why = why; return rep; };
    if (!mc || !motion || frames < 3) return fail("clip too short");

    // Containers without a real frame rate report e.g. 1000 fps; the thresholds are per second.
    double fps = frame_time > 0 ? 1.0 / frame_time : 30.0;
    if (fps < 5 || fps > 250) fps = 30.0;

    Rig rig;
    if (const char* why = rig.init(mc)) return fail(why);
    const Leg* legs = rig.legs;
    const size_t stride = mc->numberOfValuesPerFrame;
    std::vector<Frame> all(frames);
    for (int f = 0; f < frames; ++f) all[f] = rig.fk(motion + f*stride);

    double before = 0, after = 0; long edges = 0;
    for (int a = 0; a < frames; )
    {
        int b = a + 1;
        while (b < frames && len(all[b].root - all[b-1].root) < 50.0) ++b;
        if (b - a >= std::max(3, (int)(0.2 * fps)))
        {
            Solver S(opt, fps, std::vector<Frame>(all.begin()+a, all.begin()+b));
            S.solve_root_drift();
            S.detect_contacts();
            if (!S.runs[0].empty() || !S.runs[1].empty())
            {
                S.level_root();
                S.place_anchors();
                S.lower_pelvis();
                rep.floor_y = (float)S.floor;
                const std::vector<V3> c[2] = {S.foot_correction(0), S.foot_correction(1)};
                for (int f = 0; f < S.n; ++f)
                {
                    float* row = motion + (size_t)(a + f) * stride;
                    rig.move_root(row, S.root[f]);
                    rep.max_root_shift = std::max(rep.max_root_shift, (float)len(S.root[f]));
                    for (int s = 0; s < 2; ++s)
                    {
                        if (S.on[s][f]) ++rep.contact_frames;
                        if (len(c[s][f]) > 1e-3 && !solve_leg(mc, legs[s], row, S.fk[f], s, c[s][f]) && S.on[s][f]) ++rep.overreach;
                    }
                }
                // Re-run FK for the "after" figure: what the file really plays.
                Frame prev;
                for (int f = 0; f < S.n; ++f)
                {
                    const Frame now = rig.fk(motion + (size_t)(a+f)*stride);
                    for (int s = 0; s < 2; ++s) if (f && S.on[s][f] && S.on[s][f-1])
                    {
                        before += len_xz(S.fk[f].ball[s] - S.fk[f-1].ball[s]) * fps;
                        after  += len_xz(now.ball[s] - prev.ball[s]) * fps;
                        ++edges;
                    }
                    prev = now;
                }
            }
        }
        a = b;
    }
    if (!rep.contact_frames) return fail("no foot contacts found");
    rep.ok = true;
    if (edges) { rep.skate_before = (float)(before/edges); rep.skate_after = (float)(after/edges); }
    return rep;
}

// ════════════════════════════════════════════════════════════════════════════
//  Live version
// ════════════════════════════════════════════════════════════════════════════
struct FootLockLive::State
{
    Rig rig;
    const char* why = nullptr;
    LiveFootLockOptions opt;

    bool  started = false, has_floor = false;
    Frame prev;                         // previous input frame
    V3    root;                         // offset added to the root
    double floor = 0, drop = 0;         // ball height of a planted foot; pelvis lowering
    struct Foot
    {
        bool   planted = false;
        double slow_s = 0;              // how long it has qualified as planted
        double speed = 0;               // smoothed, cm/s
        double low_y = 0;               // recent lowest height, rises slowly
        V3     anchor;                  // world target while planted
        V3     c;                       // displacement of the foot relative to the corrected root
    } foot[2];

    static double gain(double dt, double tau) { return 1 - std::exp(-dt / tau); }

    void reset(const Frame& now)
    {
        started = true; has_floor = false;
        root = {}; last_body = {}; drop = 0;
        floor = std::min(now.ball[0].y, now.ball[1].y);
        for (int s = 0; s < 2; ++s) { foot[s] = Foot(); foot[s].speed = 1e3; foot[s].low_y = floor; }
    }

    int step(float* row, double dt)
    {
        const Frame now = rig.fk(row);
        if (!started || dt > 0.5 || len(now.root - prev.root) > std::max(50.0, 1500.0 * dt)) { reset(now); prev = now; return 0; }
        dt = std::max(dt, 1e-3);

        // What the planted feet did this frame is root drift: judge the other foot without it.
        V3 drift; int support = 0;
        for (int s = 0; s < 2; ++s) if (foot[s].planted) { drift = drift + now.ball[s] - prev.ball[s]; ++support; }
        if (support) drift = drift * (1.0 / support);
        const double lowest = std::min(now.ball[0].y, now.ball[1].y);
        for (int s = 0; s < 2; ++s)
        {
            Foot& F = foot[s];
            const V3 d = now.ball[s] - prev.ball[s];
            const double raw = len(d) / dt;
            const double v = F.planted ? raw : std::min(raw, support ? len(d - drift) / dt : raw);
            F.speed += (v - F.speed) * gain(dt, opt.speed_tau_s);
            F.low_y = lowest < F.low_y ? lowest : F.low_y + (lowest - F.low_y) * gain(dt, 0.5);
            const double height = now.ball[s].y - F.low_y;
            const V3 shown = prev.ball[s] + shown_offset(s);        // where the foot was drawn last frame
            if (F.planted)
            {
                const V3 pull = now.ball[s] + root - F.anchor;
                if (F.speed > opt.hold_speed || height > opt.height_band || len(pull) > opt.max_pull)
                    { F.planted = false; F.slow_s = 0; }
            }
            else
            {
                F.slow_s = F.speed < opt.enter_speed && height < opt.height_band ? F.slow_s + dt : 0;
                if (F.slow_s >= opt.enter_s)
                {
                    F.planted = true;
                    // The first contact defines the floor; a foot far off it stands on something else.
                    if (!has_floor || std::fabs(shown.y - floor) > 15.0) { floor = shown.y; has_floor = true; }
                    F.anchor = shown;
                }
            }
        }

        // Steer the root toward where the planted feet want it.
        V3 want; support = 0;
        for (int s = 0; s < 2; ++s) if (foot[s].planted)
        {
            foot[s].anchor.y += (floor - foot[s].anchor.y) * gain(dt, 0.1);
            want = want + foot[s].anchor - now.ball[s]; ++support;
        }
        if (support) root = root + (want * (1.0 / support) - root) * gain(dt, opt.root_tau_s);
        else         root = root * (1 - gain(dt, opt.drift_tau_s));

        // The legs take up the rest; lower the pelvis if one cannot reach.
        double need = 0;
        for (int s = 0; s < 2; ++s) if (foot[s].planted)
        {
            const V3 d = now.hip[s].p + root - (foot[s].anchor + now.ankle[s].p - now.ball[s]);
            const double L = reach(now, s), h = len_xz(d);
            if (len(d) > L && h < L) need = std::max(need, std::min(5.0, d.y - std::sqrt(L*L - h*h)));
        }
        drop += (need - drop) * gain(dt, 0.06);
        const V3 body = root - V3{0, drop, 0};
        rig.move_root(row, body);
        int planted = 0;
        for (int s = 0; s < 2; ++s)
        {
            Foot& F = foot[s];
            if (F.planted) { F.c = F.anchor - now.ball[s] - body; planted |= 1 << s; }
            else
            {
                F.c = F.c * (1 - gain(dt, opt.release_tau_s));
                // Not through the floor, within reason: a deep dip means the floor is out of date.
                if (has_floor) F.c.y = std::max(F.c.y, std::min(3.0, floor - now.ball[s].y - body.y));
            }
            if (len(F.c) > 1e-3) solve_leg(rig.mc, rig.legs[s], row, now, s, F.c);
        }
        last_body = body;
        prev = now;
        return planted;
    }

    V3 last_body;
    V3 shown_offset(int s) const { return last_body + foot[s].c; }
};

// The loader refuses channel lookups and reads on a clip without motion, which is
// what a streaming writer holds: present the caller's row as a one-frame clip.
struct OneFrameClip
{
    BVH_MotionCapture* mc;
    const unsigned int frames, values;
    explicit OneFrameClip(BVH_MotionCapture* m) : mc(m), frames(m->numberOfFrames), values(m->motionValuesSize)
    {
        mc->numberOfFrames = 1;
        mc->motionValuesSize = mc->numberOfValuesPerFrame;
    }
    ~OneFrameClip() { mc->numberOfFrames = frames; mc->motionValuesSize = values; }
};

FootLockLive::FootLockLive() = default;
FootLockLive::~FootLockLive() = default;

const char* FootLockLive::init(BVH_MotionCapture* mc, const LiveFootLockOptions& opt)
{
    state_.reset(new State);
    state_->opt = opt;
    const OneFrameClip clip(mc);
    const char* why = state_->rig.init(mc);
    if (why) state_.reset();
    return why;
}

int FootLockLive::step(float* row, float dt)
{
    if (!state_) return 0;
    const OneFrameClip clip(state_->rig.mc);
    return state_->step(row, dt);
}

void FootLockLive::reset() { if (state_) state_->started = false; }
