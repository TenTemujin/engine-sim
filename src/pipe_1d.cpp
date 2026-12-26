// One-dimensional compressible duct solver for exhaust pipes.
//
// Copyright (c) 2026 Arcindweld. MIT License (see LICENSE).
//
// See pipe_1d.h for the model and the reference it was ported from.

#include "../include/pipe_1d.h"

#include <algorithm>
#include <cmath>

#ifdef __AVX2__
#include <immintrin.h>
#endif

namespace {
    constexpr double Pi = 3.14159265358979323846;
    constexpr double MinDensityFraction = 1e-6;   // floor on rho A, as in the reference
}

Pipe1D::Pipe1D() {
    m_n = 0;
    m_dx = 0.0;
    m_gamma = 1.4;
    m_R = 287.0;
    m_cv = m_R / (m_gamma - 1);
    m_cp = m_gamma * m_cv;
    m_Tw = 700.0;
    m_friction = 0.005;
    m_invDx = 0.0;
    m_invG1 = 1.0 / (m_gamma - 1);
    m_maxSignalSpeed = 0.0;
    m_avgMassFlow[0] = m_avgMassFlow[1] = 0.0;
}

Pipe1D::~Pipe1D() {
    /* void */
}

void Pipe1D::initialize(const Parameters &params) {
    m_fuelHeat = params.fuelHeat;
    m_fuelOxygen = params.fuelOxygen;
    m_waveDamping = params.waveDamping;
    m_meanMomentum = 0.0;
    m_gamma = params.heatCapacityRatio;
    m_R = params.specificGasConstant;
    m_cv = m_R / (m_gamma - 1);
    m_cp = m_gamma * m_cv;
    m_Tw = params.wallTemperature;
    m_friction = params.frictionFactor;

    double L = 0.0;
    for (const Section &s : params.sections) L += s.length;

    int n = static_cast<int>(L / params.cellSize + 0.2);   // rather longer ones: the shortest sets the time step
    n = std::max(n, params.minCells);
    n = std::min(n, std::max(params.maxCells, params.minCells));
    m_n = n;
    m_dx = L / n;

    // area(x): linear taper of the diameter inside each section (cone)
    auto area = [&](double x) {
        double a = 0.0;
        const size_t count = params.sections.size();
        for (size_t s = 0; s < count; ++s) {
            const Section &sec = params.sections[s];
            if (x <= a + sec.length || s + 1 == count) {
                const double f = (sec.length > 0)
                    ? std::min(1.0, std::max(0.0, (x - a) / sec.length))
                    : 1.0;
                const double d = sec.inletDiameter + (sec.outletDiameter - sec.inletDiameter) * f;
                return Pi * d * d / 4;
            }
            a += sec.length;
        }
        return 0.0;
    };

    m_A.assign(n, 0.0);
    m_Af.assign(n + 1, 0.0);
    m_D.assign(n, 0.0);
    for (int i = 0; i < n; ++i) {
        m_A[i] = area((i + 0.5) * m_dx);
        m_D[i] = std::sqrt(4 * m_A[i] / Pi);
    }
    m_Af[0] = m_A[0];
    m_Af[n] = m_A[n - 1];
    for (int j = 1; j < n; ++j) m_Af[j] = 0.5 * (m_A[j - 1] + m_A[j]);
    m_invA.assign(n, 0.0);
    m_invD.assign(n, 0.0);
    for (int i = 0; i < n; ++i) {
        m_invA[i] = 1.0 / m_A[i];
        m_invD[i] = 1.0 / m_D[i];
    }
    m_invDx = 1.0 / m_dx;
    m_invG1 = 1.0 / (m_gamma - 1);
    m_invR.assign(n, 0.0);

    m_q1.assign(n, 0.0);
    m_q2.assign(n, 0.0);
    m_q3.assign(n, 0.0);
    m_r.assign(n, 0.0);
    m_u.assign(n, 0.0);
    m_p.assign(n, 0.0);
    for (int k = 0; k < ScalarCount; ++k) {
        m_qs[k].assign(n, 0.0);
        m_x[k].assign(n, 0.0);
    }
    for (int k = 0; k < FluxCount; ++k) m_f[k].assign(n + 1, 0.0);
    for (auto &b : m_b) b.assign(n, 0.0);
    m_maxSignalSpeed = 0.0;

    const double rho0 = params.initialPressure / (m_R * params.initialTemperature);
    for (int i = 0; i < n; ++i) {
        m_q1[i] = rho0 * m_A[i];
        m_q2[i] = 0.0;
        m_q3[i] = params.initialPressure / (m_gamma - 1) * m_A[i];
        for (int k = 0; k < ScalarCount; ++k) m_qs[k][i] = rho0 * params.initialScalars[k] * m_A[i];
    }

    m_avgMassFlow[0] = m_avgMassFlow[1] = 0.0;
    computePrimitives();
}

void Pipe1D::computePrimitives() {
    const double g1 = m_gamma - 1;
    double smax = 0.0;
    for (int i = 0; i < m_n; ++i) {
        const double rr = m_q1[i] / m_A[i];
        const double uu = m_q2[i] / m_q1[i];
        const double E = m_q3[i] / m_A[i];
        m_r[i] = rr;
        m_invR[i] = 1.0 / rr;
        m_u[i] = uu;
        m_p[i] = std::max(1.0, g1 * (E - 0.5 * rr * uu * uu));
        for (int k = 0; k < ScalarCount; ++k) {
            m_x[k][i] = std::min(1.0, std::max(0.0, m_qs[k][i] / m_q1[i]));
        }
        const double v = std::fabs(uu) + std::sqrt(m_gamma * m_p[i] / rr);
        if (v > smax) smax = v;
    }
    m_maxSignalSpeed = smax;
}

Pipe1D::State Pipe1D::state(int i) const {
    State s;
    s.rho = m_r[i];
    s.u = m_u[i];
    s.p = m_p[i];
    for (int k = 0; k < ScalarCount; ++k) s.x[k] = m_x[k][i];
    return s;
}

// HLLC flux per unit area (Toro, 3rd ed., sec. 10.4-10.5), with the passive
// scalars carried by the mass flux of the side holding the contact wave.
void Pipe1D::hllc(const State &L, const State &R, double *F) const {
    const double invG1 = m_invG1;
    const double rL = L.rho, uL = L.u, pL = L.p;
    const double rR = R.rho, uR = R.u, pR = R.p;
    const double invRL = 1.0 / rL, invRR = 1.0 / rR;
    const double cL = std::sqrt(m_gamma * pL * invRL), cR = std::sqrt(m_gamma * pR * invRR);
    const double EL = pL * invG1 + 0.5 * rL * uL * uL, ER = pR * invG1 + 0.5 * rR * uR * uR;
    const double SL = std::min(uL - cL, uR - cR), SR = std::max(uL + cL, uR + cR);

    if (SL >= 0) {
        F[0] = rL * uL;
        F[1] = rL * uL * uL + pL;
        F[2] = uL * (EL + pL);
        for (int k = 0; k < ScalarCount; ++k) F[3 + k] = F[0] * L.x[k];
        return;
    }
    if (SR <= 0) {
        F[0] = rR * uR;
        F[1] = rR * uR * uR + pR;
        F[2] = uR * (ER + pR);
        for (int k = 0; k < ScalarCount; ++k) F[3 + k] = F[0] * R.x[k];
        return;
    }

    const double Ss =
        (pR - pL + rL * uL * (SL - uL) - rR * uR * (SR - uR))
        / (rL * (SL - uL) - rR * (SR - uR));
    if (Ss >= 0) {
        const double w = SL - uL;
        const double k = rL * w / (SL - Ss);
        F[0] = rL * uL + SL * (k - rL);
        F[1] = rL * uL * uL + pL + SL * (k * Ss - rL * uL);
        F[2] = uL * (EL + pL) + SL * (k * (EL * invRL + (Ss - uL) * (Ss + pL * invRL / w)) - EL);
        for (int s = 0; s < ScalarCount; ++s) F[3 + s] = F[0] * L.x[s];
    }
    else {
        const double w = SR - uR;
        const double k = rR * w / (SR - Ss);
        F[0] = rR * uR + SR * (k - rR);
        F[1] = rR * uR * uR + pR + SR * (k * Ss - rR * uR);
        F[2] = uR * (ER + pR) + SR * (k * (ER * invRR + (Ss - uR) * (Ss + pR * invRR / w)) - ER);
        for (int s = 0; s < ScalarCount; ++s) F[3 + s] = F[0] * R.x[s];
    }
}

void Pipe1D::setEndFlux(int side, const double *flux) {
    const int j = endFace(side);
    for (int k = 0; k < FluxCount; ++k) m_f[k][j] = flux[k];
}

void Pipe1D::getEndFlux(int side, double *flux) const {
    const int j = endFace(side);
    for (int k = 0; k < FluxCount; ++k) flux[k] = m_f[k][j];
}

void Pipe1D::applyWallEnd(int side) {
    const int i = endCell(side), j = endFace(side);
    m_f[0][j] = 0.0;
    m_f[1][j] = m_p[i] * m_Af[j];
    m_f[2][j] = 0.0;
    for (int k = 0; k < ScalarCount; ++k) m_f[3 + k][j] = 0.0;
}

// Open end to still gas at (pAtm, TAtm): method-of-characteristics boundary
// (Blair, "Design and Simulation of Four-Stroke Engines", sec. 2.16-2.17).
// The Riemann invariant leaving the pipe through the end cell is kept,
// J = u + 2c/(gamma-1) (right end) or u - 2c/(gamma-1) (left end).
//   outflow: boundary pressure = pAtm, state reached isentropically from the
//            end cell; a supersonic exit keeps the cell state.
//   inflow:  the gas comes from rest at (pAtm, TAtm) and expands isentropically
//            to the boundary pressure, cp T_b + u_b^2/2 = cp TAtm,
//            p_b = pAtm (T_b/TAtm)^(gamma/(gamma-1)), while the invariant of
//            the (possibly much hotter) pipe gas fixes u_b for that p_b: the
//            contact between the two gases sits at the boundary, pressure and
//            velocity are continuous across it, the sound speed is not.  For a
//            small suction this gives the acoustic inflow u ~ dp/(rho c), which
//            keeps a pipe at rest at rest (a Bernoulli ghost velocity ~ sqrt(dp)
//            is unstable to round-off).
void Pipe1D::applyOpenEnd(int side, double pAtm, double TAtm, const double *scalarsAtm) {
    const int i = endCell(side), j = endFace(side);
    const double g = m_gamma, g1 = g - 1, k2 = 2 / g1;
    const double r = m_r[i], u = m_u[i], p = m_p[i];
    const double c = std::sqrt(g * p / r);
    const double af = m_Af[j];

    // outward-facing velocity and the invariant carried out of the pipe
    const double un = u * side;
    const double J = un + k2 * c;

    double rb, ub, pb;               // boundary state, ub in the outward direction
    bool inflow = false;
    if (un >= c && p >= pAtm) {
        // supersonic exit above the outside pressure: nothing comes back
        rb = r; ub = un; pb = p;
    }
    else {
        const double cb = c * std::pow(pAtm / p, g1 / (2 * g));
        const double ubOut = J - k2 * cb;
        if (ubOut >= 0) {
            pb = pAtm;
            rb = r * std::pow(pAtm / p, 1 / g);
            ub = ubOut;
        }
        else {
            inflow = true;
            // solve  v - J + k2 * c * (pb(v) / p)^ex = 0  for v < 0, with the
            // cold side's Bernoulli pressure pb(v) = pAtm (1 - v^2/(2 cp TAtm))^(g/g1)
            const double ex = g1 / (2 * g);
            const double ca2 = g * (m_R * TAtm);
            const double vMax = std::sqrt(2 * ca2 / (g + 1));   // sonic inflow from stagnation
            const double invCpTa = 1.0 / (m_cp * TAtm);
            double v = ubOut;
            if (-v > vMax) v = -vMax;
            for (int it = 0; it < 30; ++it) {
                const double tb = std::max(1e-6, 1 - 0.5 * v * v * invCpTa);   // T_b / TAtm
                const double pbv = pAtm * std::pow(tb, g / g1);
                const double ratio = std::pow(pbv / p, ex);
                const double f = v - J + k2 * c * ratio;
                const double dpb = pAtm * (g / g1) * std::pow(tb, g / g1 - 1) * (-v * invCpTa);
                const double df = 1 + k2 * c * ex * ratio / pbv * dpb;
                const double step = f / df;
                v -= step;
                if (v > 0) v = 0;
                if (-v > vMax) v = -vMax;
                if (std::fabs(step) < 1e-6 * std::max(1.0, std::fabs(v))) break;
            }
            const double Tb = TAtm - 0.5 * v * v / m_cp;
            pb = pAtm * std::pow(Tb / TAtm, g / g1);
            rb = pb / (m_R * Tb);
            ub = v;
        }
    }

    // Euler flux of the boundary state in the +x direction
    const double ux = ub * side;
    const double Eb = pb / g1 + 0.5 * rb * ub * ub;
    m_f[0][j] = rb * ux * af;
    m_f[1][j] = (rb * ux * ux + pb) * af;
    m_f[2][j] = ux * (Eb + pb) * af;
    for (int k = 0; k < ScalarCount; ++k) {
        const double xk = inflow ? scalarsAtm[k] : m_x[k][i];
        m_f[3 + k][j] = rb * ux * xk * af;
    }
}

// One MUSCL-Hancock step (reference: stepPipe).  Slopes are minmod-limited
// differences of the primitive variables; the half-step predictor uses the
// linearised primitive equations; interior face fluxes come from HLLC; the
// end fluxes were set by the owner.  Sources: area change p dA/dx, wall
// friction 2 f rho |u| A / D and Reynolds-analogy heat transfer.
#ifdef _MSC_VER
#define PIPE_INLINE __forceinline
#else
#define PIPE_INLINE inline __attribute__((always_inline))
#endif

namespace {
    // One double, or four at a time where the processor has AVX2. Both run the
    // same code, so the ends of a pipe see the same scheme as its middle.
    PIPE_INLINE double load(const double *p, double) { return *p; }
    PIPE_INLINE void store(double *p, double v) { *p = v; }
    PIPE_INLINE double vmin(double a, double b) { return a < b ? a : b; }
    PIPE_INLINE double vmax(double a, double b) { return a > b ? a : b; }
    PIPE_INLINE double vabs(double a) { return std::fabs(a); }
    PIPE_INLINE double vsqrt(double a) { return std::sqrt(a); }
    PIPE_INLINE bool positive(double a) { return a > 0; }
    PIPE_INLINE bool notNegative(double a) { return a >= 0; }
    PIPE_INLINE bool both(bool a, bool b) { return a && b; }
    PIPE_INLINE double select(bool m, double a, double b) { return m ? a : b; }
    PIPE_INLINE double largest(double a) { return a; }

#ifdef __AVX2__
    struct Vec4 {
        __m256d v;
        PIPE_INLINE Vec4() {}
        PIPE_INLINE Vec4(__m256d x) : v(x) {}
        PIPE_INLINE Vec4(double x) : v(_mm256_set1_pd(x)) {}
    };

    PIPE_INLINE Vec4 operator+(Vec4 a, Vec4 b) { return _mm256_add_pd(a.v, b.v); }
    PIPE_INLINE Vec4 operator-(Vec4 a, Vec4 b) { return _mm256_sub_pd(a.v, b.v); }
    PIPE_INLINE Vec4 operator*(Vec4 a, Vec4 b) { return _mm256_mul_pd(a.v, b.v); }
    PIPE_INLINE Vec4 operator/(Vec4 a, Vec4 b) { return _mm256_div_pd(a.v, b.v); }
    PIPE_INLINE Vec4 load(const double *p, Vec4) { return _mm256_loadu_pd(p); }
    PIPE_INLINE void store(double *p, Vec4 a) { _mm256_storeu_pd(p, a.v); }
    PIPE_INLINE Vec4 vmin(Vec4 a, Vec4 b) { return _mm256_min_pd(a.v, b.v); }
    PIPE_INLINE Vec4 vmax(Vec4 a, Vec4 b) { return _mm256_max_pd(a.v, b.v); }
    PIPE_INLINE Vec4 vabs(Vec4 a) { return _mm256_andnot_pd(_mm256_set1_pd(-0.0), a.v); }
    PIPE_INLINE Vec4 vsqrt(Vec4 a) { return _mm256_sqrt_pd(a.v); }
    PIPE_INLINE Vec4 positive(Vec4 a) { return _mm256_cmp_pd(a.v, _mm256_setzero_pd(), _CMP_GT_OQ); }
    PIPE_INLINE Vec4 notNegative(Vec4 a) { return _mm256_cmp_pd(a.v, _mm256_setzero_pd(), _CMP_GE_OQ); }
    PIPE_INLINE Vec4 both(Vec4 a, Vec4 b) { return _mm256_and_pd(a.v, b.v); }
    PIPE_INLINE Vec4 select(Vec4 m, Vec4 a, Vec4 b) { return _mm256_blendv_pd(b.v, a.v, m.v); }
    PIPE_INLINE double largest(Vec4 a) {
        double x[4];
        _mm256_storeu_pd(x, a.v);
        return vmax(vmax(x[0], x[1]), vmax(x[2], x[3]));
    }

    using Wide = Vec4;
    constexpr int WideSize = 4;
#else
    using Wide = double;
    constexpr int WideSize = 1;
#endif

    template <class V> PIPE_INLINE V minmod(V a, V b) {
        const V smaller = select(positive(vabs(b) - vabs(a)), a, b);
        return select(positive(a * b), smaller, V(0.0));
    }
}

// Limited slopes and the half-step predictor: the evolved face states of a
// cell. `flat` leaves the slopes out, for the cells at the ends.
template <class V> PIPE_INLINE void Pipe1D::predict(int i, double h, bool flat) {
    const double *in[FaceStateSize] = { m_r.data(), m_u.data(), m_p.data() };
    for (int k = 0; k < ScalarCount; ++k) in[3 + k] = m_x[k].data();

    V q[FaceStateSize], d[FaceStateSize], e[FaceStateSize];
    for (int k = 0; k < FaceStateSize; ++k) {
        q[k] = load(in[k] + i, V());
        d[k] = flat
            ? V(0.0)
            : minmod(q[k] - load(in[k] + i - 1, V()), load(in[k] + i + 1, V()) - q[k]);
    }

    const V mh = V(-h), half = V(0.5);
    e[0] = mh * (q[1] * d[0] + q[0] * d[1]);
    e[1] = mh * (q[1] * d[1] + d[2] * load(m_invR.data() + i, V()));
    e[2] = mh * (V(m_gamma) * q[2] * d[1] + q[1] * d[2]);
    for (int k = 0; k < ScalarCount; ++k) e[3 + k] = mh * q[1] * d[3 + k];

    for (int side = 0; side < 2; ++side) {
        V b[FaceStateSize];
        for (int k = 0; k < FaceStateSize; ++k) {
            const V offset = half * d[k];
            b[k] = (side == 0 ? q[k] - offset : q[k] + offset) + e[k];
        }

        // Fall back to the cell itself where the predictor went out of range
        const auto valid = both(positive(b[0]), positive(b[2]));
        for (int k = 0; k < FaceStateSize; ++k) {
            store(m_b[side * FaceStateSize + k].data() + i, select(valid, b[k], q[k]));
        }
    }
}

// The flux of hllc() without branches: picks the side that holds the contact
// wave, whose flux is the upwind one if its outer wave runs the same way.
template <class V> PIPE_INLINE void Pipe1D::faceFlux(int j) {
    const V gamma = V(m_gamma), invG1 = V(m_invG1), half = V(0.5), zero = V(0.0), one = V(1.0);
    const std::vector<double> *left = &m_b[FaceStateSize], *right = &m_b[0];
    const V rL = load(left[0].data() + j - 1, V()), rR = load(right[0].data() + j, V());
    const V uL = load(left[1].data() + j - 1, V()), uR = load(right[1].data() + j, V());
    const V pL = load(left[2].data() + j - 1, V()), pR = load(right[2].data() + j, V());

    // One division for both, they are the slow part
    const V invRLR = one / (rL * rR);
    const V invRL = invRLR * rR, invRR = invRLR * rL;
    const V cL = vsqrt(gamma * pL * invRL), cR = vsqrt(gamma * pR * invRR);
    const V SL = vmin(uL - cL, uR - cR), SR = vmax(uL + cL, uR + cR);
    const V mL = rL * (SL - uL), mR = rR * (SR - uR);
    const V Ss = (pR - pL + mL * uL - mR * uR) / (mL - mR);

    const auto fromLeft = notNegative(Ss);
    const V r = select(fromLeft, rL, rR), u = select(fromLeft, uL, uR), p = select(fromLeft, pL, pR);
    const V invR = select(fromLeft, invRL, invRR);
    const V S = select(fromLeft, SL, SR), m = select(fromLeft, mL, mR);
    const V wave = select(fromLeft, vmin(SL, zero), vmax(SR, zero));

    const V E = p * invG1 + half * r * u * u;
    const V dS = S - Ss;
    const V invMdS = one / (m * dS);
    const V k = m * m * invMdS;
    const V area = load(m_Af.data() + j, V());
    const V mass = (r * u + wave * (k - r)) * area;
    store(m_f[0].data() + j, mass);
    store(m_f[1].data() + j, (r * u * u + p + wave * (k * Ss - r * u)) * area);
    store(m_f[2].data() + j,
        (u * (E + p) + wave * (k * (E * invR + (Ss - u) * (Ss + p * dS * invMdS)) - E)) * area);
    for (int s = 0; s < ScalarCount; ++s) {
        const V x = select(fromLeft,
            load(left[3 + s].data() + j - 1, V()), load(right[3 + s].data() + j, V()));
        store(m_f[3 + s].data() + j, mass * x);
    }
}

// Conservative update with the sources, then the new primitive state. Returns
// the signal speed for the owner's CFL estimate.
template <class V> PIPE_INLINE V Pipe1D::update(int i, double dt) {
    const V kdt = V(dt * m_invDx), vdt = V(dt), half = V(0.5), one = V(1.0), zero = V(0.0);
    const auto change = [&](int k) {
        return kdt * (load(m_f[k].data() + i + 1, V()) - load(m_f[k].data() + i, V()));
    };

    const V A = load(m_A.data() + i, V()), invA = load(m_invA.data() + i, V());
    const V r = load(m_r.data() + i, V()), u = load(m_u.data() + i, V()), p = load(m_p.data() + i, V());
    const V T = p * V(1.0 / m_R) * load(m_invR.data() + i, V());
    const V friction = V(2 * m_friction) * r * vabs(u) * A * load(m_invD.data() + i, V());
    const V dA = load(m_Af.data() + i + 1, V()) - load(m_Af.data() + i, V());

    const V m1 = vmax(load(m_q1.data() + i, V()) - change(0), V(MinDensityFraction) * A);
    const V m2 = load(m_q2.data() + i, V()) - change(1) + vdt * (p * dA * V(m_invDx) - friction * u);
    const V m3 = load(m_q3.data() + i, V()) - change(2) + vdt * friction * V(m_cp) * (V(m_Tw) - T);
    store(m_q1.data() + i, m1);
    store(m_q2.data() + i, m2);
    store(m_q3.data() + i, m3);

    const V invQ1 = one / m1;
    for (int k = 0; k < ScalarCount; ++k) {
        const V q = vmin(vmax(load(m_qs[k].data() + i, V()) - change(3 + k), zero), m1);
        store(m_qs[k].data() + i, q);
        store(m_x[k].data() + i, q * invQ1);
    }

    const V rr = m1 * invA, uu = m2 * invQ1, invR = A * invQ1;
    const V pp = vmax(V(m_gamma - 1) * (m3 * invA - half * rr * uu * uu), one);
    store(m_r.data() + i, rr);
    store(m_invR.data() + i, invR);
    store(m_u.data() + i, uu);
    store(m_p.data() + i, pp);
    return vabs(uu) + vsqrt(V(m_gamma) * pp * invR);
}

void Pipe1D::advance(double dt) {
    const int n = m_n;
    const double h = 0.5 * dt / m_dx;

    predict<double>(0, h, true);
    // The last few cells are done as one more full vector that overlaps the one before
    int i = 1;
    for (; i + WideSize <= n - 1; i += WideSize) predict<Wide>(i, h, false);
    if (i < n - 1 && n - 1 - WideSize >= 1) predict<Wide>(n - 1 - WideSize, h, false);
    else for (; i < n - 1; ++i) predict<double>(i, h, false);
    if (n > 1) predict<double>(n - 1, h, true);

    for (i = 1; i + WideSize <= n; i += WideSize) faceFlux<Wide>(i);
    if (i < n && n - WideSize >= 1) faceFlux<Wide>(n - WideSize);
    else for (; i < n; ++i) faceFlux<double>(i);

    Wide fastest = Wide(0.0);
    double smax = 0.0;
    for (i = 0; i + WideSize <= n; i += WideSize) fastest = vmax(fastest, update<Wide>(i, dt));
    for (; i < n; ++i) smax = vmax(smax, update<double>(i, dt));
    m_maxSignalSpeed = vmax(smax, largest(fastest));
    if (m_waveDamping > 0) dampWaves(dt);
    if (m_fuelHeat > 0) burn(dt);
}

void Pipe1D::dampWaves(double dt) {
    double sum = 0.0;
    for (int i = 0; i < m_n; ++i) sum += m_q2[i];
    constexpr double meanTime = 0.05;
    m_meanMomentum += (sum / m_n - m_meanMomentum) * dt / (meanTime + dt);

    // The total energy stays, what the motion loses warms up the gas
    const double loss = 1 - std::exp(-m_waveDamping * dt);
    for (int i = 0; i < m_n; ++i) {
        m_q2[i] -= loss * (m_q2[i] - m_meanMomentum);
        const double u = m_q2[i] / m_q1[i];
        m_u[i] = u;
        m_p[i] = std::max(1.0, (m_gamma - 1) * (m_q3[i] * m_invA[i] - 0.5 * m_r[i] * u * u));
    }
}

// Afterfire: fuel and oxygen that the cylinders didn't use burn in the pipe once
// they meet and are hot enough. x[0] is the fuel, x[1] the oxygen.
void Pipe1D::burn(double dt) {
    constexpr double leastFuel = 1E-3, leastOxygen = 0.01;
    for (int i = 0; i < m_n; ++i) {
        const double fuel = std::min(m_x[0][i], m_x[1][i] / m_fuelOxygen);
        if (fuel < leastFuel || m_x[1][i] < leastOxygen) continue;

        // Ignition delay of gasoline at about 1 atm: 2 ms at 1200 K, 65 ms at 1000 K
        const double T = temperature(i);
        double rate = 500.0 * std::exp(-21000.0 * (1 / T - 1.0 / 1200));

        // A mixture that is inside the flammability limits also catches fire from
        // the hot gas next to it, at the speed of a turbulent flame
        if (fuel > 0.007 && m_x[1][i] > 0.08) {
            constexpr double flameSpeed = 60.0, flameTemperature = 1500.0;
            const double hottest = std::max(
                temperature(std::max(i - 1, 0)), temperature(std::min(i + 1, m_n - 1)));
            if (std::max(hottest, T) > flameTemperature) rate += flameSpeed / m_dx;
        }

        const double burnt = fuel * (1 - std::exp(-rate * dt)) * m_q1[i] * m_dx;
        // Constant heat capacities of cold gas would make it far too hot
        constexpr double heatCapacityCorrection = 0.6;
        const double scalars[ScalarCount] = { -burnt, -burnt * m_fuelOxygen };
        addToCell(i, 0.0, 0.0, heatCapacityCorrection * m_fuelHeat * burnt, scalars);
    }
}

double Pipe1D::totalMass() const {
    double m = 0.0;
    for (int i = 0; i < m_n; ++i) m += m_q1[i] * m_dx;
    return m;
}

double Pipe1D::totalEnergy() const {
    double e = 0.0;
    for (int i = 0; i < m_n; ++i) e += m_q3[i] * m_dx;
    return e;
}

void Pipe1D::setCellState(int i, double rho, double u, double p, const double *scalars) {
    m_q1[i] = rho * m_A[i];
    m_q2[i] = rho * u * m_A[i];
    m_q3[i] = (p / (m_gamma - 1) + 0.5 * rho * u * u) * m_A[i];
    for (int k = 0; k < ScalarCount; ++k) m_qs[k][i] = rho * (scalars ? scalars[k] : 0.0) * m_A[i];
    m_r[i] = rho;
    m_invR[i] = 1.0 / rho;
    m_u[i] = u;
    m_p[i] = p;
    for (int k = 0; k < ScalarCount; ++k) m_x[k][i] = scalars ? scalars[k] : 0.0;
}

void Pipe1D::addToCell(int i, double dMass, double dMomentum, double dEnergy, const double *dScalarMass) {
    const double inv = 1.0 / m_dx;
    m_q1[i] += dMass * inv;
    m_q2[i] += dMomentum * inv;
    m_q3[i] += dEnergy * inv;
    if (m_q1[i] < MinDensityFraction * m_A[i]) m_q1[i] = MinDensityFraction * m_A[i];
    for (int k = 0; k < ScalarCount; ++k) {
        m_qs[k][i] += dScalarMass[k] * inv;
        if (m_qs[k][i] < 0) m_qs[k][i] = 0;
        else if (m_qs[k][i] > m_q1[i]) m_qs[k][i] = m_q1[i];
    }
    const double rr = m_q1[i] * m_invA[i];
    const double uu = m_q2[i] / m_q1[i];
    const double E = m_q3[i] * m_invA[i];
    m_r[i] = rr;
    m_invR[i] = 1.0 / rr;
    m_u[i] = uu;
    m_p[i] = std::max(1.0, (m_gamma - 1) * (E - 0.5 * rr * uu * uu));
    for (int k = 0; k < ScalarCount; ++k) m_x[k][i] = m_qs[k][i] / m_q1[i];
    const double v = std::fabs(uu) + std::sqrt(m_gamma * m_p[i] * m_invR[i]);
    if (v > m_maxSignalSpeed) m_maxSignalSpeed = v;
}
