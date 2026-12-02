#ifndef TRI_SDF_CCD_H
#define TRI_SDF_CCD_H

#include "../objects/sdf.h"

#include <algorithm>

#define MAX_GSS_STEPS 100

struct tri_sdf_hit{ //helper struct
    bool hit = false;
    double t;
    vec3 bay_coord; //u,v,w
    vec3 p;
    vec3 n;
    double gap;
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
        start[0] = a0; start[1] = b0; start[2] = c0;
        end[0] = a1;   end[1] = b1;   end[2] = c1;
    }

    //HELPERS ==================================================
    // corner k (0 = a, 1 = b, 2 = c) at time t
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
        double best_score = std::numeric_limits<double>::max(); //I guess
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
};

template <typename F> double gss_minimize(double lo, double hi, F f, double tol){ //template for inline lambdas
    constexpr double r  = 0.6180339887498949; // paper: r = phi^-1
    constexpr double rc = 1.0 - r;            // paper: r_{-1} = 1 - r  (~0.382)

    // Lines 3-5: four probe points at 0, 0.382, 0.618, 1 of the interval
    double x0 = lo;
    double x1 = lo + (hi - lo) * rc;
    double x2 = lo + (hi - lo) * r;
    double x3 = hi;
    double f0 = f(x0), f1 = f(x1), f2 = f(x2), f3 = f(x3);

    // Line 6 (sign fixed: keep going while the bracket is still WIDER than tol)
    for (int i = 0; i < MAX_GSS_STEPS && (x3 - x0) > tol; ++i) {
        if (std::min(f0, f1) < std::min(f2, f3)) {
            // Lines 8-12: minimum is on the left -> drop the right segment, shift points right, compute one new point on the left
            x3 = x2; f3 = f2;
            x2 = x1; f2 = f1;
            x1 = r * x2 + rc * x0;
            f1 = f(x1);
        } else {
            // Lines 14-18: same but mirror directions lol
            x0 = x1; f0 = f1;
            x1 = x2; f1 = f2;
            x2 = r * x1 + rc * x3;
            f2 = f(x2);
        }
    }

    // Lines 21-29: return the best of left end, middle, right end
    double xmid = 0.5 * (x0 + x3);
    double fmid = f(xmid);

    if (f0 < fmid && f0 < f3){
        return x0;
    }
    if (fmid < f3){
        return xmid;
    }
    
    return x3;
}

#endif
