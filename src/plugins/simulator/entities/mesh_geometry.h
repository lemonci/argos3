/**
 * @file <argos3/plugins/simulator/entities/mesh_geometry.h>
 *
 * A triangle soup loaded from a glTF/GLB file, for entities that are
 * bounded by real geometry rather than by a primitive shape.
 *
 * This deliberately lives outside the photorealism plugin. That plugin
 * links Filament (and its own libc++) behind a symbol firewall, so
 * nothing else may pull its glTF reader in; and physics has no business
 * depending on the renderer being compiled at all. The loader here is a
 * vendored single-header parser and produces nothing but positions and
 * indices.
 *
 * @author Giovanni Beltrame - <giovanni.beltrame@polymtl.ca>
 */

#ifndef MESH_GEOMETRY_H
#define MESH_GEOMETRY_H

#include <argos3/core/utility/datatypes/datatypes.h>
#include <argos3/core/utility/math/vector3.h>

#include <string>
#include <vector>

namespace argos {

   /**
    * Triangles in the prop's own frame, with the scale already applied
    * but not the position or the orientation: those stay on the entity
    * so that two props sharing a model and a scale can share one
    * physics shape.
    *
    * Positions are floats, not Real. A city block is a couple of
    * million vertices, physics engines take floats anyway, and storing
    * doubles would double the footprint to buy precision no collision
    * query can use.
    */
   struct SMeshGeometry {

      /** Vertex positions as x,y,z triplets */
      std::vector<float> Vertices;
      /** Triangle corners, three indices into Vertices per triangle */
      std::vector<UInt32> Indices;
      /** Axis-aligned bounds of the above */
      CVector3 MinCorner;
      CVector3 MaxCorner;
      /** Triangles dropped because their material was excluded */
      size_t ExcludedTriangles = 0;
      /** Distinct material names that were excluded, for reporting */
      std::vector<std::string> ExcludedMaterials;

      inline size_t GetTriangleCount() const {
         return Indices.size() / 3;
      }

      inline size_t GetVertexCount() const {
         return Vertices.size() / 3;
      }

      inline bool IsEmpty() const {
         return Indices.empty();
      }

   };

   /**
    * Reads every triangle of a glTF or GLB file into s_geometry.
    *
    * Node transforms are composed down the hierarchy, so the result is
    * in the file's own root frame; f_scale is applied on top. Note that
    * glTF is Y-up and ARGoS is Z-up and nothing here converts between
    * them, exactly as the photorealism medium does not: the conversion
    * belongs in the entity's orientation attribute, which keeps one
    * transform chain shared by the renderer and the physics rather than
    * two that can drift apart.
    *
    * Primitives whose material name contains any of
    * vec_excluded_materials (matched case-insensitively as a substring)
    * are skipped, unless the name also matches vec_kept_materials,
    * which wins. This is not a nicety. Game scenery models foliage,
    * fabric and signage as flat alpha-cut cards that the renderer looks
    * straight through; as collision geometry they are invisible walls.
    *
    * The override exists because substring matching over an artist's
    * naming is blunt in both directions, and getting it wrong is
    * expensive and quiet. In the Amazon Lumberyard Bistro, "leaves"
    * excludes the foliage cards and also
    * Pavement_Cobblestone_Wet_Leaves, which is roadway: robots then
    * fall through the street. "foliage" excludes the cards and also
    * Foliage_Trunk, which is a solid tree. Neither is expressible by
    * tightening the exclusions alone.
    *
    * @throws CARGoSException if the file cannot be read or parsed
    */
   void LoadMeshGeometry(const std::string& str_file,
                         Real f_scale,
                         const std::vector<std::string>& vec_excluded_materials,
                         const std::vector<std::string>& vec_kept_materials,
                         SMeshGeometry& s_geometry);

}

#endif
