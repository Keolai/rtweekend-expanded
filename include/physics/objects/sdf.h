#ifndef PHYSICS_phy_sdf_H
#define PHYSICS_phy_sdf_H

#include "../hittable.h"
#include "../utilities/aabb.h"

//should only be grid-sdfs 
//data from here: tovacinni.github.io/sdf-explorer
class phy_sdf : public phy_hittable
{
public:
    phy_sdf() {}

    // signed distance from pos to the surface (negative inside)
    double distance(const vec3 &pos) const
    {
        return 0.0;
    }

    // surface normal at pos (gradient of the distance field)
    vec3 normal_at(const vec3 &pos) const
    {
        return vec3(0.);
    }

    bool hit(const ray &r, interval ray_t, phy_hit_record &rec) override
    {
        return false;
    }

    phy_aabb bounding_box() const override
    {
        return phy_aabb();
    }

    void position(vec3 &newPos) override
    {
    }

    void update_state() override
    {
    }

    double hit_adjuster() const override
    {
        return 0.0;
    }

    bool is_inside(const ray &r) const override
    {
        return false;
    }

    vec3 closest_point_on_surface(const vec3 &pos) const override
    {
        return vec3(0.);
    }

    std::vector<vec3> get_vertices() const override
    {
        return {};
    }

    std::vector<edge> get_edges() override
    {
        return {};
    }

    bool edge_hit(edge &e, phy_hit_record &rec) override
    {
        return false;
    }
};

#endif
