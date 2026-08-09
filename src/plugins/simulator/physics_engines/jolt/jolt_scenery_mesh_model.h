/**
 * @file <argos3/plugins/simulator/physics_engines/jolt/jolt_scenery_mesh_model.h>
 *
 * @author Giovanni Beltrame - <giovanni.beltrame@polymtl.ca>
 */

#ifndef JOLT_SCENERY_MESH_MODEL_H
#define JOLT_SCENERY_MESH_MODEL_H

namespace argos {
   class CJoltSceneryMeshModel;
   class CSceneryMeshEntity;
}

#include <argos3/plugins/simulator/physics_engines/jolt/jolt_single_body_object_model.h>

namespace argos {

   /**
    * A static body whose shape is the scenery's own triangles.
    *
    * The mesh is built in the model's frame and the entity's pose goes
    * on the body, so two entities sharing a model, a scale and a
    * material filter share one acceleration structure.
    */
   class CJoltSceneryMeshModel : public CJoltSingleBodyObjectModel {

   public:

      CJoltSceneryMeshModel(CJoltEngine& c_engine,
                            CSceneryMeshEntity& c_entity);

      virtual ~CJoltSceneryMeshModel() {}

   };

}

#endif
