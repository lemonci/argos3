/**
 * @file <argos3/plugins/simulator/physics_engines/jolt/jolt_shape_manager.h>
 *
 * Caches Jolt collision shapes so that entities with the same
 * dimensions share them.
 *
 * @author Giovanni Beltrame - <giovanni.beltrame@polymtl.ca>
 */

#ifndef JOLT_SHAPE_MANAGER_H
#define JOLT_SHAPE_MANAGER_H

#include <argos3/plugins/simulator/physics_engines/jolt/jolt_common.h>

#include <functional>
#include <string>
#include <vector>

namespace argos {

   struct SMeshGeometry;

   class CJoltShapeManager {

   public:

      static JPH::RefConst<JPH::Shape> RequestBox(const JPH::Vec3& c_half_extents);

      /** A cylinder with the axis along z (ARGoS convention) */
      static JPH::RefConst<JPH::Shape> RequestCylinder(float f_half_height,
                                                       float f_radius);

      /**
       * A triangle mesh, for static scenery. Building the acceleration
       * structure over a city block takes seconds and tens of
       * megabytes, so the result is cached under str_key: place the
       * same model twice and both entities share one shape, which is
       * why the pose is left to the body rather than baked into the
       * triangles. The key must therefore capture everything that
       * changes the triangles, including b_double_sided. The geometry
       * arrives behind fun_geometry so that a cache hit never pays to
       * read the model file, which for a city block is hundreds of
       * megabytes.
       *
       * With b_double_sided every triangle is emitted twice, once in
       * each winding. Jolt ignores back faces throughout the
       * simulation and offers no per-shape override
       * (PhysicsSystem.cpp sets EBackFaceMode::IgnoreBackFaces for
       * both the narrow phase and CCD), so a triangle wound the wrong
       * way is a wall a robot can drive into and not back out of.
       * Imported art assets are full of them. The duplicate survives
       * MeshShapeSettings::Sanitize(), which deduplicates by rotating
       * indices and so treats the two windings as different triangles.
       */
      static JPH::RefConst<JPH::Shape> RequestMesh(
         const std::string& str_key,
         const std::function<const SMeshGeometry&()>& fun_geometry,
         bool b_double_sided);

   private:

      struct SBox {
         JPH::Vec3 HalfExtents;
         JPH::RefConst<JPH::Shape> Shape;
      };

      struct SCylinder {
         float HalfHeight;
         float Radius;
         JPH::RefConst<JPH::Shape> Shape;
      };

      struct SMesh {
         std::string Key;
         JPH::RefConst<JPH::Shape> Shape;
      };

      static std::vector<SBox> m_vecBoxes;
      static std::vector<SCylinder> m_vecCylinders;
      static std::vector<SMesh> m_vecMeshes;

   };

}

#endif
