/**
 * @file <argos3/plugins/simulator/entities/mesh_geometry.cpp>
 *
 * @author Giovanni Beltrame - <giovanni.beltrame@polymtl.ca>
 */

#include "mesh_geometry.h"

#include <argos3/core/utility/configuration/argos_exception.h>

#include <algorithm>
#include <cctype>
#include <limits>

#define CGLTF_IMPLEMENTATION
#include "cgltf.h"

namespace argos {

   /****************************************/
   /****************************************/

   static std::string ToLower(const std::string& str_text) {
      std::string strLower(str_text);
      std::transform(strLower.begin(), strLower.end(), strLower.begin(),
                     [](unsigned char c) { return char(std::tolower(c)); });
      return strLower;
   }

   static bool Matches(const std::string& str_name,
                       const std::vector<std::string>& vec_patterns) {
      for(const std::string& str_pattern : vec_patterns) {
         if(str_name.find(str_pattern) != std::string::npos) {
            return true;
         }
      }
      return false;
   }

   static bool IsExcluded(const char* pch_material,
                          const std::vector<std::string>& vec_excluded,
                          const std::vector<std::string>& vec_kept) {
      if(vec_excluded.empty()) {
         return false;
      }
      /* A primitive with no material cannot be matched by name, so it
       * is kept: dropping it would silently lose collision geometry */
      if(pch_material == nullptr) {
         return false;
      }
      std::string strName(ToLower(pch_material));
      /* The keep list wins, so a broad exclusion can be carved out
       * rather than having to be made exact */
      return Matches(strName, vec_excluded) && !Matches(strName, vec_kept);
   }

   /****************************************/
   /****************************************/

   void LoadMeshGeometry(const std::string& str_file,
                         Real f_scale,
                         const std::vector<std::string>& vec_excluded_materials,
                         const std::vector<std::string>& vec_kept_materials,
                         SMeshGeometry& s_geometry) {
      cgltf_options sOptions = {};
      cgltf_data* psData = nullptr;
      if(cgltf_parse_file(&sOptions, str_file.c_str(), &psData) !=
         cgltf_result_success) {
         THROW_ARGOSEXCEPTION("Cannot parse the glTF file \"" << str_file
                              << "\" (is it a valid .gltf or .glb?)");
      }
      if(cgltf_load_buffers(&sOptions, psData, str_file.c_str()) !=
         cgltf_result_success) {
         cgltf_free(psData);
         THROW_ARGOSEXCEPTION("Cannot load the buffers of \"" << str_file
                              << "\"; an external .bin file may be missing");
      }
      /* Match case-insensitively, so the patterns from the XML do not
       * have to reproduce the asset's capitalisation exactly */
      std::vector<std::string> vecExcluded, vecKept;
      for(const std::string& str_pattern : vec_excluded_materials) {
         if(!str_pattern.empty()) {
            vecExcluded.push_back(ToLower(str_pattern));
         }
      }
      for(const std::string& str_pattern : vec_kept_materials) {
         if(!str_pattern.empty()) {
            vecKept.push_back(ToLower(str_pattern));
         }
      }
      s_geometry.Vertices.clear();
      s_geometry.Indices.clear();
      s_geometry.ExcludedTriangles = 0;
      s_geometry.ExcludedMaterials.clear();
      float fMin[3] = {std::numeric_limits<float>::max(),
                       std::numeric_limits<float>::max(),
                       std::numeric_limits<float>::max()};
      float fMax[3] = {std::numeric_limits<float>::lowest(),
                       std::numeric_limits<float>::lowest(),
                       std::numeric_limits<float>::lowest()};
      const float fScale = float(f_scale);
      /* Every node with a mesh, wherever it sits in the hierarchy */
      for(cgltf_size unNode = 0; unNode < psData->nodes_count; ++unNode) {
         const cgltf_node& sNode = psData->nodes[unNode];
         if(sNode.mesh == nullptr) {
            continue;
         }
         /* Column-major, and it walks the parent chain for us */
         cgltf_float pfWorld[16];
         cgltf_node_transform_world(&sNode, pfWorld);
         for(cgltf_size unPrim = 0; unPrim < sNode.mesh->primitives_count; ++unPrim) {
            const cgltf_primitive& sPrim = sNode.mesh->primitives[unPrim];
            if(sPrim.type != cgltf_primitive_type_triangles) {
               continue;
            }
            const cgltf_accessor* psPositions = nullptr;
            for(cgltf_size unAttr = 0; unAttr < sPrim.attributes_count; ++unAttr) {
               if(sPrim.attributes[unAttr].type == cgltf_attribute_type_position) {
                  psPositions = sPrim.attributes[unAttr].data;
                  break;
               }
            }
            if(psPositions == nullptr || psPositions->count == 0) {
               continue;
            }
            const char* pchMaterial = (sPrim.material != nullptr) ?
               sPrim.material->name : nullptr;
            const cgltf_size unTriangles = (sPrim.indices != nullptr) ?
               sPrim.indices->count / 3 : psPositions->count / 3;
            if(IsExcluded(pchMaterial, vecExcluded, vecKept)) {
               s_geometry.ExcludedTriangles += size_t(unTriangles);
               std::string strName(pchMaterial);
               if(std::find(s_geometry.ExcludedMaterials.begin(),
                            s_geometry.ExcludedMaterials.end(),
                            strName) == s_geometry.ExcludedMaterials.end()) {
                  s_geometry.ExcludedMaterials.push_back(strName);
               }
               continue;
            }
            /* Indices are local to this primitive's vertex block */
            const UInt32 unBase = UInt32(s_geometry.Vertices.size() / 3);
            for(cgltf_size unVertex = 0; unVertex < psPositions->count; ++unVertex) {
               cgltf_float pfLocal[3] = {0.0f, 0.0f, 0.0f};
               cgltf_accessor_read_float(psPositions, unVertex, pfLocal, 3);
               /* Column-major: column k starts at pfWorld[4 * k] */
               float pfPoint[3];
               for(int i = 0; i < 3; ++i) {
                  pfPoint[i] = fScale *
                     (pfWorld[i] * pfLocal[0] +
                      pfWorld[4 + i] * pfLocal[1] +
                      pfWorld[8 + i] * pfLocal[2] +
                      pfWorld[12 + i]);
                  fMin[i] = std::min(fMin[i], pfPoint[i]);
                  fMax[i] = std::max(fMax[i], pfPoint[i]);
               }
               s_geometry.Vertices.insert(s_geometry.Vertices.end(),
                                          pfPoint, pfPoint + 3);
            }
            if(sPrim.indices != nullptr) {
               for(cgltf_size unIndex = 0; unIndex + 2 < sPrim.indices->count;
                   unIndex += 3) {
                  for(int i = 0; i < 3; ++i) {
                     s_geometry.Indices.push_back(
                        unBase + UInt32(cgltf_accessor_read_index(sPrim.indices,
                                                                  unIndex + i)));
                  }
               }
            }
            else {
               for(cgltf_size unVertex = 0; unVertex + 2 < psPositions->count;
                   unVertex += 3) {
                  for(int i = 0; i < 3; ++i) {
                     s_geometry.Indices.push_back(unBase + UInt32(unVertex + i));
                  }
               }
            }
         }
      }
      cgltf_free(psData);
      if(s_geometry.Vertices.empty()) {
         s_geometry.MinCorner = CVector3::ZERO;
         s_geometry.MaxCorner = CVector3::ZERO;
      }
      else {
         s_geometry.MinCorner.Set(fMin[0], fMin[1], fMin[2]);
         s_geometry.MaxCorner.Set(fMax[0], fMax[1], fMax[2]);
      }
   }

   /****************************************/
   /****************************************/

}
