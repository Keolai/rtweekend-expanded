#ifndef TRI_SDF_CCD_H
#define TRI_SDF_CCD_H

#include "../objects/sdf.h"

#include <algorithm>
#include <limits>

#define MAX_GSS_STEPS 100
#define TOUCH_SEARCHES 4 // THIS HAS TO STAY 4

template <typename F>
double gss_minimize(double lo, double hi, F f, double tol)
{                                            // template for inline lambdas
    constexpr double r = 0.6180339887498949; // paper: r = phi^-1
    constexpr double rc = 1.0 - r;           // paper: r_{-1} = 1 - r  (~0.382)

    // Lines 3-5: four probe points at 0, 0.382, 0.618, 1 of the interval
    double x0 = lo;
    double x1 = lo + (hi - lo) * rc;
    double x2 = lo + (hi - lo) * r;
    double x3 = hi;
    double f0 = f(x0), f1 = f(x1), f2 = f(x2), f3 = f(x3);

    // Line 6 (sign fixed: keep going while the bracket is still WIDER than tol)
    for (int i = 0; i < MAX_GSS_STEPS && (x3 - x0) > tol; ++i)
    {
        if (std::min(f0, f1) < std::min(f2, f3))
        {
            // Lines 8-12: minimum is on the left -> drop the right segment, shift points right, compute one new point on the left
            x3 = x2;
            f3 = f2;
            x2 = x1;
            f2 = f1;
            x1 = r * x2 + rc * x0;
            f1 = f(x1);
        }
        else
        {
            // Lines 14-18: same but mirror directions lol
            x0 = x1;
            f0 = f1;
            x1 = x2;
            f1 = f2;
            x2 = r * x1 + rc * x3;
            f2 = f(x2);
        }
    }

    // Lines 21-29: return the best of left end, middle, right end
    double xmid = 0.5 * (x0 + x3);
    double fmid = f(xmid);

    if (f0 < fmid && f0 < f3)
    {
        return x0;
    }
    if (fmid < f3)
    {
        return xmid;
    }

    return x3;
}

struct tri_sdf_hit
{ // helper struct
    bool hit = false;
    double t;
    vec3 bay_coord; // u,v,w
    vec3 p;
    vec3 n;
    double gap;

    int extra_count = 0;
    vec3 extra_p[2];
    vec3 extra_n[2];
    double extra_gap[2];
    vec3 extra_bary[2];
};

// a triangle whose corners move in straight lines from start[k] (t = 0) to end[k] (t = 1) over one rigid step
// paper section 4.1
struct moving_tri
{
    vec3 start[3]; // a0, b0, c0
    vec3 end[3];   // a1, b1, c1
    const phy_sdf &sdf;
    double margin; // skin, contact is found at phi = margin instead of phi = 0

    moving_tri(const phy_sdf &sdf, const vec3 &a0, const vec3 &b0, const vec3 &c0,
               const vec3 &a1, const vec3 &b1, const vec3 &c1, double margin)
        : sdf(sdf), margin(margin)
    {
        start[0] = a0;
        start[1] = b0;
        start[2] = c0;
        end[0] = a1;
        end[1] = b1;
        end[2] = c1;
    }

    // HELPERS ==================================================
    //  corner k (0 = a, 1 = b, 2 = c) at time t
    vec3 vert(int k, double t) const
    {
        return (1.0 - t) * start[k] + t * end[k];
    }

    // point with barycentric coords (u, v, w) at time t
    vec3 point_at(double u, double v, double w, double t) const
    {
        return u * vert(0, t) + v * vert(1, t) + w * vert(2, t);
    }

    vec3 point_at(const vec3 &bary, double t) const
    {
        return point_at(bary.x(), bary.y(), bary.z(), t);
    }

    // displacement over the whole step of the point (u, v, w), constant because the motion is linear
    vec3 velocity(double u, double v, double w) const
    {
        return u * (end[0] - start[0]) + v * (end[1] - start[1]) + w * (end[2] - start[2]);
    }

    vec3 velocity(const vec3 &bary) const
    {
        return velocity(bary.x(), bary.y(), bary.z());
    }

    // signed distance shifted by the skin, <= 0 means touching
    double phi_m(const vec3 &x) const
    {
        return (sdf.distance(x) - margin);
    }

    // paper section 4.4
    vec3 starting_bary() const
    {
        const vec3 corners[3] = {vec3(1, 0, 0), vec3(0, 1, 0), vec3(0, 0, 1)};

        int best = 0;
        double best_score = std::numeric_limits<double>::max(); // I guess
        for (int k = 0; k < 3; k++)
        {
            vec3 x = vert(k, 0.0);
            double score = dot(velocity(corners[k]), sdf.normal_at(x));
            if (score < best_score)
            {
                best_score = score;
                best = k;
            }
        }

        return corners[best]; // the search starts at this bary with t = 0
    }

    // ALGORITHM 2 SECTIONS ==================================================
    // THIS USES LAMBDAS !

    // paper algorithm 2, TEMPORAL half: bary is fixed, find a better t, t_end only shrinks, latest time of hit
    // When is the point closest to the surface?
    double temporal_step(const vec3 &bary, double t, double &t_end, double tol) const
    {
        vec3 x = point_at(bary, t);
        double p = phi_m(x);

        if (p <= 0) // already touching at t, so the first touch is at or before t?
        {
            t_end = std::min(t_end, t);
            return gss_minimize(0.0, t, [&](double tau)
                                { return std::fabs(phi_m(point_at(bary, tau))); }, tol);
        }

        // outside: which way in time is the surface? (only sign matters)
        double approach = dot(sdf.normal_at(x), velocity(bary));
        if (approach > 0) // moving away, closest point was earlier
        {
            return gss_minimize(0.0, t, [&](double tau)
                                { return phi_m(point_at(bary, tau)); }, tol);
        }
        return gss_minimize(t, t_end, [&](double tau)
                            { return phi_m(point_at(bary, tau)); }, tol);
    }

    // paper algorithm 2, SPATIAL half: t is fixed, slide bary toward the deepest point
    // Frank-Wolfe : What is the deepest point on the triangle at the time?
    void spatial_step(vec3 &bary, double t, double &t_end, double tol) const
    {
        const vec3 corners[3] = {vec3(1, 0, 0), vec3(0, 1, 0), vec3(0, 0, 1)};

        vec3 x = point_at(bary, t);
        if (phi_m(x) <= 0)
        {
            t_end = std::min(t_end, t);
        }

        // support vertex (eq 15): the corner furthest dhit_regionhill along the gradient
        vec3 g = sdf.normal_at(x); // gradient
        int k = 0;
        double best = dot(vert(0, t), g);
        for (int i = 1; i < 3; i++)
        {
            double s = dot(vert(i, t), g);
            if (s < best)
            {
                best = s;
                k = i;
            }
        }
        // line search from bary toward that corner
        vec3 from = bary;
        vec3 to = corners[k];
        double alpha = gss_minimize(0.0, 1.0, [&](double a)
                                    { return phi_m(point_at((1 - a) * from + a * to, t)); }, tol);
        bary = (1 - alpha) * from + alpha * to;
    }
    // END OF ALGORITHM 2 SECTIONS ==================================================

    // Algorithm 2 full search
    bool search_from(vec3 &bary, double &t, double scale) const
    {
        t = 0;
        double t_end = 1;
        for (int i = 0; i < 32; i++)
        {
            vec3 old_bary = bary;
            double old_t = t;
            t = temporal_step(bary, t, t_end, 1e-5);
            spatial_step(bary, t, t_end, 1e-5);
            if (std::fabs(t - old_t) < 1e-6 && (bary - old_bary).length() < 1e-6)
            {
                break;
            }
        }
        return (phi_m(point_at(bary, t)) <= 1e-4 * scale) || (t_end < 1.0);
    }

    // paper 4.5 / Macklin DCD: deepest point inside the sub triangle (corner barys sub[0..2]) at fixed time t
    // returns the bary on the WHOLE triangle
    // A Unified Discrete Collision Framework for Triangle Primitives
    vec3 sub_triangle_dcd(const vec3 sub[3], double t) const
    {
        vec3 p0 = point_at(sub[0], t);
        vec3 p1 = point_at(sub[1], t);
        vec3 p2 = point_at(sub[2], t);
        moving_tri frozen(sdf, p0, p1, p2, p0, p1, p2, margin); // start == end, time doesn't matter

        vec3 b = vec3(1 / 3.0, 1 / 3.0, 1 / 3.0);
        double unused_t_end = 1.0;
        for (int i = 0; i < 16; i++)
        {
            vec3 old_b = b;
            frozen.spatial_step(b, 0.0, unused_t_end, 1e-5);
            if ((b - old_b).length() < 1e-6)
            {
                break;
            }
        }
        // sub triangle bary to whole triangle bary
        return b.x() * sub[0] + b.y() * sub[1] + b.z() * sub[2];
    }
};

// paper algorithm 2: first time of impact between a moving triangle and the sdf!
// corners go a0 -> a1 etc over the step, t in [0, 1] is the fraction of the step
inline bool triangle_sdf_ccd(const phy_sdf &sdf,
                             const vec3 &a0, const vec3 &b0, const vec3 &c0,
                             const vec3 &a1, const vec3 &b1, const vec3 &c1,
                             double margin, double scale, tri_sdf_hit &out)
{
    moving_tri tri(sdf, a0, b0, c0, a1, b1, c1, margin);

    const vec3 starts[TOUCH_SEARCHES] = {vec3(1, 0, 0), vec3(0, 1, 0), vec3(0, 0, 1), vec3(1 / 3.0, 1 / 3.0, 1 / 3.0)};

    out.hit = false;

    // WARNING: this loop is not in the paper, to help find global minimum (not promised in FW)
    // we need it due to our SDFs, our fields dont have perfect gradients,
    // we start with each corner and the center (starts), since this usually solves getting stuck at local minma
    for (int s = 0; s < TOUCH_SEARCHES; s++)
    {
        vec3 bary = starts[s];
        double t;
        if (tri.search_from(bary, t, scale) && (!out.hit || t < out.t)) // keep the earliest hit
        {
            out.hit = true;
            out.t = t;
            out.bay_coord = bary;
        }
        // can also return early if a hit is detected.
    }

    if (!out.hit)
    {
        return false;
    }

    out.p = tri.point_at(out.bay_coord, out.t);
    out.n = sdf.normal_at(out.p);
    out.gap = sdf.distance(tri.point_at(out.bay_coord, 0.0));

    // END OF MAIN HIT TESTING

    // paper 4.5: adaptive subdivision, look for simultaneous contacts in the 2 sub triangles without x_c
    // one test of subdivisions should be okay
    const vec3 A(1, 0, 0), B(0, 1, 0), C(0, 0, 1), G(1 / 3.0, 1 / 3.0, 1 / 3.0);
    const vec3 regions[3][3] = {{B, C, G},  // A: u smallest
                                {A, G, C},  // B: v smallest
                                {A, B, G}}; // C: w smallest
    double u = out.bay_coord.x(), v = out.bay_coord.y(), w = out.bay_coord.z();
    int hit_region = 2; // index of sub triangle that contains the first hit
    if (u <= v && u <= w)
    {
        hit_region = 0;
    }
    else if (v <= u && v <= w)
    {
        hit_region = 1;
    }

    double accept = margin; // tolerance 
    for (int r = 0; (r < 3 && out.extra_count < 2); r++)
    {
        if (r == hit_region)
        {
            continue;
        }
        vec3 bary = tri.sub_triangle_dcd(regions[r], out.t);
        vec3 p = tri.point_at(bary, out.t);
        if (tri.phi_m(p) > accept)
        {
            continue; // nothing touching
        }
        if ((p - out.p).length() < 1e-4) // same point as x_c (ended on the shared edge)
        {
            continue;
        }
        out.extra_p[out.extra_count] = p;
        out.extra_n[out.extra_count] = sdf.normal_at(p);
        out.extra_gap[out.extra_count] = sdf.distance(tri.point_at(bary, 0.0));
        out.extra_bary[out.extra_count] = bary;
        
        out.extra_count++;
    }

    return true;
}

#endif
