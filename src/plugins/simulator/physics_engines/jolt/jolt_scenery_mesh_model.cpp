/**
 * @file <argos3/plugins/simulator/physics_engines/jolt/jolt_scenery_mesh_model.cpp>
 *
 * @author Giovanni Beltrame - <giovanni.beltrame@polymtl.ca>
 */

#include "jolt_scenery_mesh_model.h"

#include <argos3/plugins/simulator/entities/scenery_mesh_entity.h>
#include <argos3/plugins/simulator/physics_engines/jolt/jolt_shape_manager.h>

namespace argos {

   /****************************************/
   /****************************************/

   CJoltSceneryMeshModel::CJoltSceneryMeshModel(CJoltEngine& c_engine,
                                                CSceneryMeshEntity& c_entity) :
      CJoltSingleBodyObjectModel(c_engine, c_entity) {
      SAnchor& sAnchor = c_entity.GetEmbodiedEntity().GetOriginAnchor();
      /* The triangles are in the model's frame with the scale applied;
       * the entity's pose rides on the body, which is what lets two
       * copies of a model share one built shape */
      JPH::BodyCreationSettings cSettings(
         CJoltShapeManager::RequestMesh(
            c_entity.GetGeometryKey(),
            [&c_entity]() -> const SMeshGeometry& {
               return c_entity.GetGeometry();
            },
            c_entity.IsDoubleSided()),
         ToJolt(sAnchor.Position),
         ToJolt(sAnchor.Orientation),
         JPH::EMotionType::Static,
         JoltLayers::NON_MOVING);
      cSettings.mFriction = c_engine.GetDefaultFriction();
      CreateBody(cSettings, &sAnchor,
                 JPH::Vec3::sZero(), JPH::Quat::sIdentity());
      /* The shape owns its own copy of the triangles now, and for a
       * city block the loader's copy is tens of megabytes that nothing
       * will read again */
      c_entity.ReleaseGeometry();
      UpdateEntityStatus();
   }

   /****************************************/
   /****************************************/

   REGISTER_STANDARD_JOLT_OPERATIONS_ON_ENTITY(CSceneryMeshEntity,
                                               CJoltSceneryMeshModel);

   /****************************************/
   /****************************************/

}
