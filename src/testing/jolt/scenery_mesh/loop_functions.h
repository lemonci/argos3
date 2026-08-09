#ifndef JOLT_SCENERY_MESH_LOOP_FUNCTIONS_H
#define JOLT_SCENERY_MESH_LOOP_FUNCTIONS_H

#include <argos3/core/simulator/loop_functions.h>

namespace argos {
   class CFootBotEntity;
}

using namespace argos;

/**
 * Checks that a <scenery_mesh> collides against its own triangles, and
 * that ARGoS sensors can see it.
 *
 * A foot-bot drives at a wall loaded from a glTF file. Two things have
 * to happen, and they fail independently:
 *
 * 1. The robot must stop at the wall's surface. Physics only.
 *
 * 2. Its proximity sensor must report the wall before it gets there.
 *    This is the reason the scenery is an ARGoS entity rather than a
 *    bare Jolt body: CJoltEngine::CheckIntersectionWithRay takes the
 *    single closest hit and DISCARDS it when the body carries no user
 *    data, the way the <floor> plugin's body does. Scenery added that
 *    way would stop a robot while telling every range sensor the path
 *    was clear, which is worse than not being there at all.
 *
 * The wall in the asset is wound inside out on purpose, so the same
 * scene run with double_sided="false" must let the robot straight
 * through: that is what makes the default worth having, and it pins
 * the behaviour down rather than leaving it to a comment.
 */
class CSceneryMeshLoopFunctions : public CLoopFunctions {

public:

   virtual void Init(TConfigurationNode& t_tree);
   virtual void PostStep();
   virtual void PostExperiment();

private:

   CFootBotEntity* m_pcRobot = nullptr;
   /* Where the wall's near face is, and how close the robot's hull
    * should come to it; both from the XML */
   Real m_fWallFace = 0.0;
   Real m_fStopTolerance = 0.0;
   /* Whether the robot is expected to be stopped at all */
   bool m_bExpectStop = true;
   /* Whether the proximity sensor must report the wall */
   bool m_bExpectProximity = true;
   /* Furthest x reached, and the best proximity reading seen */
   Real m_fMaxX = -1.0e9;
   Real m_fMaxProximity = 0.0;

};

#endif
