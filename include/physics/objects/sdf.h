#ifndef PHYSICS_phy_sdf_H
#define PHYSICS_phy_sdf_H

#include "../hittable.h"
#include "../utilities/aabb.h"
#include "../outside_libraries/npy.hpp"

#include <algorithm>
#include <cstdint>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

//should only be grid-sdfs
//data from here: tovacinni.github.io/sdf-explorer
//surface has 2M points per shape, grid is 1M
// grid .npz layout: volume.npy = (N, N, N) float32, fortran order, indexed [x, y, z]
//                   axis.npy   = (N,) float32, grid coordinates (same for x, y, z)
class phy_sdf : public phy_hittable
{
public:
    phy_sdf(){}
    // center: where the sdf's local origin goes in the world, scale: uniform size multiplier
    phy_sdf(const std::string &filename, const vec3 &center = vec3(0.), double scale = 1.0)
        : filename(filename), center(center), scale(scale)
    {
        load();
        current_state.position = center;
        next_state.position = center;
    }

    // signed distance from pos to the surface (negative inside)
    double distance(const vec3 &pos) const
    {
        vec3 local = (pos - center) / scale;

        // clamp into the grid, outside it add the distance to the box (an over-estimate, fine far away)
        vec3 clamped(std::clamp(local.x(), local_min, local_max),
                     std::clamp(local.y(), local_min, local_max),
                     std::clamp(local.z(), local_min, local_max));
        double outside = (local - clamped).length();

        // continuous grid coordinates
        double gx = (clamped.x() - local_min) / cell_size;
        double gy = (clamped.y() - local_min) / cell_size;
        double gz = (clamped.z() - local_min) / cell_size;

        int i = std::min((int)gx, nx - 2);
        int j = std::min((int)gy, ny - 2);
        int k = std::min((int)gz, nz - 2);
        double fx = gx - i, fy = gy - j, fz = gz - k;

        // trilinear
        double c00 = at(i, j, k) * (1 - fx) + at(i + 1, j, k) * fx;
        double c10 = at(i, j + 1, k) * (1 - fx) + at(i + 1, j + 1, k) * fx;
        double c01 = at(i, j, k + 1) * (1 - fx) + at(i + 1, j, k + 1) * fx;
        double c11 = at(i, j + 1, k + 1) * (1 - fx) + at(i + 1, j + 1, k + 1) * fx;
        double c0 = c00 * (1 - fy) + c10 * fy;
        double c1 = c01 * (1 - fy) + c11 * fy;
        double d = c0 * (1 - fz) + c1 * fz;

        return (d + outside) * scale;
    }

    // surface normal at pos (gradient of the distance field), central differences one cell wide
    vec3 normal_at(const vec3 &pos) const
    {
        double h = cell_size * scale;
        vec3 dx(h, 0, 0), dy(0, h, 0), dz(0, 0, h);
        vec3 g(distance(pos + dx) - distance(pos - dx),
               distance(pos + dy) - distance(pos - dy),
               distance(pos + dz) - distance(pos - dz));
        if (g.length_squared() < 1e-20)
        {
            return vec3(0, 1, 0);
        }
        return unit_vector(g);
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

    void load() {
        std::ifstream file(filename, std::ios::binary);
        if (!file)
        {
            throw std::runtime_error("phy_sdf: could not open " + filename);
        }

        seek_npz_entry(file, "axis.npy");
        npy::npy_data<float> axis = npy::read_npy<float>(file);

        seek_npz_entry(file, "volume.npy");
        npy::npy_data<float> volume = npy::read_npy<float>(file);

        if (volume.shape.size() != 3 || !volume.fortran_order)
        {
            throw std::runtime_error("phy_sdf: expected a fortran-order (N, N, N) volume in " + filename);
        }

        nx = (int)volume.shape[0];
        ny = (int)volume.shape[1];
        nz = (int)volume.shape[2];
        grid = std::move(volume.data);

        local_min = axis.data.front();
        local_max = axis.data.back();
        cell_size = (local_max - local_min) / (axis.data.size() - 1);
    }

    // raw grid value, fortran order means x changes fastest
    double at(int i, int j, int k) const
    {
        return grid[i + nx * (j + ny * k)];
    }

private:
    std::string filename;

    // the grid
    std::vector<float> grid; // nx * ny * nz distances, fortran order
    int nx = 0, ny = 0, nz = 0;
    double local_min = -1.0, local_max = 1.0; // grid covers [local_min, local_max]^3 in local space
    double cell_size = 0.0;                   // spacing between samples in local space

    // placement in the world
    vec3 center = vec3(0.);
    double scale = 1.0;

    static uint32_t read_u32(const unsigned char *b) { return b[0] | (b[1] << 8) | (b[2] << 16) | ((uint32_t)b[3] << 24); }
    static uint16_t read_u16(const unsigned char *b) { return b[0] | (b[1] << 8); }
    static uint64_t read_u64(const unsigned char *b) { return read_u32(b) | ((uint64_t)read_u32(b + 4) << 32); }

    // .npz is a zip of .npy files. numpy stores them uncompressed, so walk the zip's local headers
    // and leave the stream sitting at the start of the named .npy, ready for npy::read_npy.
    static void seek_npz_entry(std::ifstream &file, const std::string &name)
    {
        file.clear();
        file.seekg(0);
        while (true)
        {
            unsigned char h[30];
            if (!file.read((char *)h, 30) || read_u32(h) != 0x04034b50)
            {
                throw std::runtime_error("phy_sdf: " + name + " not found in npz");
            }
            uint16_t flags = read_u16(h + 6);
            uint16_t method = read_u16(h + 8);
            uint64_t comp_size = read_u32(h + 18);
            uint64_t raw_size = read_u32(h + 22);

            std::string entry(read_u16(h + 26), '\0');
            std::vector<unsigned char> extra(read_u16(h + 28));
            file.read(&entry[0], entry.size());
            file.read((char *)extra.data(), extra.size());

            // numpy writes zip64, the real sizes live in the extra field
            for (size_t p = 0; p + 4 <= extra.size();)
            {
                uint16_t id = read_u16(&extra[p]), len = read_u16(&extra[p + 2]);
                if (id == 0x0001)
                {
                    size_t q = p + 4;
                    if (raw_size == 0xFFFFFFFF) { raw_size = read_u64(&extra[q]); q += 8; }
                    if (comp_size == 0xFFFFFFFF) { comp_size = read_u64(&extra[q]); }
                }
                p += 4 + len;
            }

            if (entry == name)
            {
                if (method != 0)
                {
                    throw std::runtime_error("phy_sdf: " + name + " is compressed (saved with savez_compressed?), resave with np.savez");
                }
                return; // stream is at the .npy data
            }
            if (flags & 0x8)
            {
                throw std::runtime_error("phy_sdf: npz uses data descriptors, can't skip entries");
            }
            file.seekg(comp_size, std::ios::cur);
        }
    }
};

#endif
