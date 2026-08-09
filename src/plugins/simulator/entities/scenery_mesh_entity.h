/**
 * @file <argos3/plugins/simulator/entities/scenery_mesh_entity.h>
 *
 * Static scenery whose collision geometry is the model's own triangles.
 *
 * Box and cylinder proxies approximate an environment; this does not.
 * A building keeps its doorways, a kerb keeps its height, and a street
 * keeps its camber, which matters because a proxy that is wrong in one
 * place is wrong for the planner and the physics in different ways.
 *
 * @author Giovanni Beltrame - <giovanni.beltrame@polymtl.ca>
 */

#ifndef SCENERY_MESH_ENTITY_H
#define SCENERY_MESH_ENTITY_H

namespace argos {
   class CSceneryMeshEntity;
}

#include <argos3/core/simulator/entity/composable_entity.h>
#include <argos3/core/simulator/entity/embodied_entity.h>
#include <argos3/plugins/simulator/entities/mesh_geometry.h>

#include <memory>

namespace argos {

   class CSceneryMeshEntity : public CComposableEntity {

   public:

      ENABLE_VTABLE();

      CSceneryMeshEntity();

      CSceneryMeshEntity(const std::string& str_id,
                         const std::string& str_model,
                         const CVector3& c_position,
                         const CQuaternion& c_orientation,
                         Real f_scale = 1.0);

      virtual void Init(TConfigurationNode& t_tree);

      inline CEmbodiedEntity& GetEmbodiedEntity() {
         return *m_pcEmbodiedEntity;
      }

      inline const CEmbodiedEntity& GetEmbodiedEntity() const {
         return *m_pcEmbodiedEntity;
      }

      /** Path of the glTF/GLB file this entity was built from */
      inline const std::string& GetModel() const {
         return m_strModel;
      }

      inline Real GetScale() const {
         return m_fScale;
      }

      inline const std::vector<std::string>& GetExcludedMaterials() const {
         return m_vecExcludedMaterials;
      }

      /** Patterns that override the exclusions; see the XML docs */
      inline const std::vector<std::string>& GetKeptMaterials() const {
         return m_vecKeptMaterials;
      }

      /**
       * Whether the geometry should collide from both sides. Physics
       * engines treat triangles as one-sided, and imported art assets
       * routinely contain faces wound the wrong way, which become
       * walls a robot can enter and not leave. On by default for that
       * reason; turn it off for a mesh authored for physics, where it
       * only costs.
       */
      inline bool IsDoubleSided() const {
         return m_bDoubleSided;
      }

      /**
       * Identifies the collision geometry this entity would produce:
       * everything that changes the triangles, and nothing about where
       * they are placed. Physics engines use it to share one built
       * shape between entities that would build the same one.
       */
      std::string GetGeometryKey() const;

      /**
       * The triangles, in the model's own frame with the scale applied
       * but not the pose. Physics models turn this into a collision
       * shape; keeping the pose out of it lets two entities sharing a
       * model and a scale share one shape.
       *
       * Loaded on demand, so an experiment that never reaches a
       * physics engine never pays for it.
       */
      const SMeshGeometry& GetGeometry() const;

      /**
       * Frees the triangle soup. A physics engine has copied it into
       * its own acceleration structure by then, and for a city block
       * this is tens of megabytes that nothing reads again.
       */
      void ReleaseGeometry();

      virtual std::string GetTypeDescription() const {
         return "scenery_mesh";
      }

   private:

      CEmbodiedEntity* m_pcEmbodiedEntity;
      std::string m_strModel;
      Real m_fScale;
      bool m_bDoubleSided = true;
      std::vector<std::string> m_vecExcludedMaterials;
      std::vector<std::string> m_vecKeptMaterials;
      mutable std::unique_ptr<SMeshGeometry> m_ptrGeometry;

   };

}

#endif
