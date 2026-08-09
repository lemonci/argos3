#include "loop_functions.h"

#include <argos3/core/simulator/simulator.h>
#include <argos3/core/simulator/space/space.h>
#include <argos3/core/simulator/physics_engine/physics_engine.h>
#include <argos3/core/utility/math/ray3.h>
#include <argos3/plugins/robots/foot-bot/simulator/footbot_entity.h>
#include <argos3/plugins/simulator/entities/proximity_sensor_equipped_entity.h>

#include <algorithm>
#include <cmath>

/* From footbot_entity.cpp: the hull radius that stops against the wall */
static const Real FOOTBOT_RADIUS = 0.085036758;

/****************************************/
/****************************************/

void CSceneryMeshLoopFunctions::Init(TConfigurationNode& t_tree) {
   m_pcRobot = &dynamic_cast<CFootBotEntity&>(GetSpace().GetEntity("fb"));
   GetNodeAttribute(t_tree, "wall_face", m_fWallFace);
   GetNodeAttribute(t_tree, "stop_tolerance", m_fStopTolerance);
   GetNodeAttribute(t_tree, "expect_stop", m_bExpectStop);
   GetNodeAttribute(t_tree, "expect_proximity", m_bExpectProximity);
}

/****************************************/
/****************************************/

void CSceneryMeshLoopFunctions::PostStep() {
   const CVector3& cPosition =
      m_pcRobot->GetEmbodiedEntity().GetOriginAnchor().Position;
   m_fMaxX = std::max(m_fMaxX, cPosition.GetX());
   /* The mesh includes the ground-level faces of the wall but there is
    * no terrain in this scene, so the robot must stay on the Jolt
    * floor throughout: a mesh that swallowed it would also "stop" it */
   if(std::fabs(cPosition.GetZ()) > 0.01) {
      THROW_ARGOSEXCEPTION("Foot-bot left the floor: z = " << cPosition.GetZ()
                           << "; it fell through or was pushed by the mesh");
   }
   /* Cast a ray at the wall from just outside the robot's hull, at
    * hull height. This is the entry point the proximity sensors use,
    * and it only reports bodies that belong to an ARGoS model.
    *
    * The ray has to start clear of the robot: the Jolt engine reports
    * the single closest hit, so a ray starting inside the robot hits
    * the robot, and the "ignore this entity" filter then leaves
    * nothing at all rather than falling through to the wall behind. */
   CRay3 cRay(CVector3(cPosition.GetX() + FOOTBOT_RADIUS + 0.01, 0.0, 0.1),
              CVector3(m_fWallFace + 0.3, 0.0, 0.1));
   SEmbodiedEntityIntersectionItem sItem;
   if(GetClosestEmbodiedEntityIntersectedByRay(sItem, cRay,
                                               m_pcRobot->GetEmbodiedEntity())) {
      if(sItem.IntersectedEntity->GetRootEntity().GetId() == "wall") {
         m_fMaxProximity = std::max(m_fMaxProximity, Real(1.0));
      }
   }
}

/****************************************/
/****************************************/

void CSceneryMeshLoopFunctions::PostExperiment() {
   if(m_bExpectStop) {
      Real fExpected = m_fWallFace - FOOTBOT_RADIUS;
      if(m_fMaxX > fExpected + m_fStopTolerance) {
         THROW_ARGOSEXCEPTION("Foot-bot reached x = " << m_fMaxX
                              << " but the wall's near face is at "
                              << m_fWallFace << ": it drove into the mesh "
                              "instead of being stopped at " << fExpected);
      }
      if(m_fMaxX < fExpected - m_fStopTolerance) {
         THROW_ARGOSEXCEPTION("Foot-bot only reached x = " << m_fMaxX
                              << ", short of the wall at " << fExpected
                              << ": something stopped it early");
      }
      LOG << "[TEST] stopped at x = " << m_fMaxX << ", wall face "
          << m_fWallFace << std::endl;
   }
   else {
      /* The wall is wound inside out and two-sided collision is off,
       * so the engine must not see it from this direction at all */
      if(m_fMaxX < m_fWallFace) {
         THROW_ARGOSEXCEPTION("Foot-bot stopped at x = " << m_fMaxX
                              << ", before the inside-out wall at "
                              << m_fWallFace << "; with double_sided=\"false\" "
                              "its back faces should not collide");
      }
      LOG << "[TEST] passed through the inside-out wall to x = "
          << m_fMaxX << std::endl;
   }
   if(m_bExpectProximity && m_fMaxProximity == 0.0) {
      THROW_ARGOSEXCEPTION("No ray cast ever reported the scenery mesh. The "
                           "geometry is in the physics world but invisible to "
                           "ARGoS sensors, so robots would collide with walls "
                           "their range sensors call empty space");
   }
}

/****************************************/
/****************************************/

REGISTER_LOOP_FUNCTIONS(CSceneryMeshLoopFunctions,
                        "scenery_mesh_loop_functions");
