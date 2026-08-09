/**
 * @file <argos3/plugins/simulator/physics_engines/jolt/jolt_shape_manager.cpp>
 *
 * @author Giovanni Beltrame - <giovanni.beltrame@polymtl.ca>
 */

#include "jolt_shape_manager.h"

#include <argos3/core/utility/configuration/argos_exception.h>
#include <argos3/core/utility/logging/argos_log.h>
#include <argos3/plugins/simulator/entities/mesh_geometry.h>

#include <algorithm>
#include <chrono>
#include <iomanip>

namespace argos {

   /****************************************/
   /****************************************/

   std::vector<CJoltShapeManager::SBox> CJoltShapeManager::m_vecBoxes;
   std::vector<CJoltShapeManager::SCylinder> CJoltShapeManager::m_vecCylinders;
   std::vector<CJoltShapeManager::SMesh> CJoltShapeManager::m_vecMeshes;

   /* Jolt's default convex radius (5 cm) is too large for robot-scale
    * geometry; keep it well below the smallest shape dimension */
   static float ConvexRadius(float f_min_dimension) {
      return std::min(JPH::cDefaultConvexRadius, 0.25f * f_min_dimension);
   }

   /****************************************/
   /****************************************/

   JPH::RefConst<JPH::Shape> CJoltShapeManager::RequestBox(const JPH::Vec3& c_half_extents) {
      for(const SBox& s_box : m_vecBoxes) {
         if(s_box.HalfExtents == c_half_extents) {
            return s_box.Shape;
         }
      }
      float fMinDimension = c_half_extents.ReduceMin();
      JPH::BoxShapeSettings cSettings(c_half_extents,
                                      ConvexRadius(fMinDimension));
      JPH::Shape::ShapeResult cResult = cSettings.Create();
      if(cResult.HasError()) {
         THROW_ARGOSEXCEPTION("Error creating a Jolt box shape: "
                              << cResult.GetError().c_str());
      }
      m_vecBoxes.push_back({c_half_extents, cResult.Get()});
      return m_vecBoxes.back().Shape;
   }

   /****************************************/
   /****************************************/

   JPH::RefConst<JPH::Shape> CJoltShapeManager::RequestCylinder(float f_half_height,
                                                                float f_radius) {
      for(const SCylinder& s_cylinder : m_vecCylinders) {
         if(s_cylinder.HalfHeight == f_half_height &&
            s_cylinder.Radius == f_radius) {
            return s_cylinder.Shape;
         }
      }
      /* Jolt cylinders have the axis along y; rotate it onto z */
      JPH::CylinderShapeSettings cCylinderSettings(
         f_half_height, f_radius,
         ConvexRadius(std::min(f_half_height, f_radius)));
      JPH::Shape::ShapeResult cCylinderResult = cCylinderSettings.Create();
      if(cCylinderResult.HasError()) {
         THROW_ARGOSEXCEPTION("Error creating a Jolt cylinder shape: "
                              << cCylinderResult.GetError().c_str());
      }
      JPH::RotatedTranslatedShapeSettings cSettings(
         JPH::Vec3::sZero(),
         JPH::Quat::sRotation(JPH::Vec3::sAxisX(), 0.5f * JPH::JPH_PI),
         cCylinderResult.Get());
      JPH::Shape::ShapeResult cResult = cSettings.Create();
      if(cResult.HasError()) {
         THROW_ARGOSEXCEPTION("Error creating a Jolt cylinder shape: "
                              << cResult.GetError().c_str());
      }
      m_vecCylinders.push_back({f_half_height, f_radius, cResult.Get()});
      return m_vecCylinders.back().Shape;
   }

   /****************************************/
   /****************************************/

   JPH::RefConst<JPH::Shape> CJoltShapeManager::RequestMesh(
         const std::string& str_key,
         const std::function<const SMeshGeometry&()>& fun_geometry,
         bool b_double_sided) {
      for(const SMesh& s_mesh : m_vecMeshes) {
         if(s_mesh.Key == str_key) {
            return s_mesh.Shape;
         }
      }
      const SMeshGeometry& s_geometry = fun_geometry();
      const size_t unTriangles = s_geometry.GetTriangleCount();
      if(unTriangles == 0) {
         THROW_ARGOSEXCEPTION("Cannot build a Jolt mesh shape for \"" << str_key
                              << "\": the geometry has no triangles");
      }
      auto tStart = std::chrono::steady_clock::now();
      JPH::VertexList cVertices;
      cVertices.reserve(s_geometry.GetVertexCount());
      for(size_t i = 0; i + 2 < s_geometry.Vertices.size(); i += 3) {
         cVertices.push_back(JPH::Float3(s_geometry.Vertices[i],
                                         s_geometry.Vertices[i + 1],
                                         s_geometry.Vertices[i + 2]));
      }
      JPH::IndexedTriangleList cTriangles;
      cTriangles.reserve(b_double_sided ? 2 * unTriangles : unTriangles);
      for(size_t i = 0; i + 2 < s_geometry.Indices.size(); i += 3) {
         JPH::uint32 unA = s_geometry.Indices[i];
         JPH::uint32 unB = s_geometry.Indices[i + 1];
         JPH::uint32 unC = s_geometry.Indices[i + 2];
         cTriangles.push_back(JPH::IndexedTriangle(unA, unB, unC));
         if(b_double_sided) {
            cTriangles.push_back(JPH::IndexedTriangle(unA, unC, unB));
         }
      }
      /* The constructor sanitizes: degenerate and duplicate triangles
       * are dropped here rather than by the loader */
      JPH::MeshShapeSettings cSettings(std::move(cVertices),
                                       std::move(cTriangles));
      JPH::Shape::ShapeResult cResult = cSettings.Create();
      if(cResult.HasError()) {
         THROW_ARGOSEXCEPTION("Error creating the Jolt mesh shape for \""
                              << str_key << "\": "
                              << cResult.GetError().c_str());
      }
      double fSeconds =
         std::chrono::duration<double>(std::chrono::steady_clock::now()
                                       - tStart).count();
      LOG << "[INFO] Jolt mesh shape: " << unTriangles << " triangles"
          << (b_double_sided ? " (doubled for two-sided collision)" : "")
          << ", built in " << std::fixed << std::setprecision(2) << fSeconds
          << " s" << std::endl;
      m_vecMeshes.push_back({str_key, cResult.Get()});
      return m_vecMeshes.back().Shape;
   }

   /****************************************/
   /****************************************/

}
