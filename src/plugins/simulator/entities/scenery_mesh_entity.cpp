/**
 * @file <argos3/plugins/simulator/entities/scenery_mesh_entity.cpp>
 *
 * @author Giovanni Beltrame - <giovanni.beltrame@polymtl.ca>
 */

#include "scenery_mesh_entity.h"

#include <argos3/core/simulator/space/space.h>
#include <argos3/core/simulator/simulator.h>
#include <argos3/core/utility/logging/argos_log.h>

#include <filesystem>
#include <sstream>

namespace argos {

   /****************************************/
   /****************************************/

   static void ParsePatterns(TConfigurationNode& t_tree,
                             const std::string& str_attribute,
                             std::vector<std::string>& vec_patterns) {
      std::string strValue;
      GetNodeAttributeOrDefault(t_tree, str_attribute, strValue, strValue);
      std::istringstream cPatterns(strValue);
      std::string strPattern;
      while(std::getline(cPatterns, strPattern, ',')) {
         if(!strPattern.empty()) {
            vec_patterns.push_back(strPattern);
         }
      }
   }

   /****************************************/
   /****************************************/

   CSceneryMeshEntity::CSceneryMeshEntity() :
      CComposableEntity(nullptr),
      m_pcEmbodiedEntity(nullptr),
      m_fScale(1.0) {}

   /****************************************/
   /****************************************/

   CSceneryMeshEntity::CSceneryMeshEntity(const std::string& str_id,
                                          const std::string& str_model,
                                          const CVector3& c_position,
                                          const CQuaternion& c_orientation,
                                          Real f_scale) :
      CComposableEntity(nullptr, str_id),
      m_pcEmbodiedEntity(new CEmbodiedEntity(this,
                                             "body_0",
                                             c_position,
                                             c_orientation,
                                             false)),
      m_strModel(str_model),
      m_fScale(f_scale) {
      AddComponent(*m_pcEmbodiedEntity);
   }

   /****************************************/
   /****************************************/

   void CSceneryMeshEntity::Init(TConfigurationNode& t_tree) {
      try {
         CComposableEntity::Init(t_tree);
         GetNodeAttribute(t_tree, "model", m_strModel);
         GetNodeAttributeOrDefault(t_tree, "scale", m_fScale, m_fScale);
         if(m_fScale <= 0.0) {
            THROW_ARGOSEXCEPTION("The scale must be positive, not " << m_fScale);
         }
         /* Fail here rather than deep inside the parser: a mistyped
          * model path is the most likely mistake with this entity */
         if(!std::filesystem::exists(m_strModel)) {
            THROW_ARGOSEXCEPTION("Model file \"" << m_strModel
                                 << "\" does not exist (paths are relative to "
                                 "the working directory, as they are for the "
                                 "photorealism medium's <prop>)");
         }
         GetNodeAttributeOrDefault(t_tree, "double_sided", m_bDoubleSided,
                                   m_bDoubleSided);
         ParsePatterns(t_tree, "exclude_material", m_vecExcludedMaterials);
         ParsePatterns(t_tree, "include_material", m_vecKeptMaterials);
         m_pcEmbodiedEntity = new CEmbodiedEntity(this);
         AddComponent(*m_pcEmbodiedEntity);
         m_pcEmbodiedEntity->Init(GetNode(t_tree, "body"));
         /* Scenery never moves: it is the world, not an object in it */
         m_pcEmbodiedEntity->SetMovable(false);
         UpdateComponents();
      }
      catch(CARGoSException& ex) {
         THROW_ARGOSEXCEPTION_NESTED("Failed to initialize scenery mesh entity \""
                                     << GetId() << "\".", ex);
      }
   }

   /****************************************/
   /****************************************/

   const SMeshGeometry& CSceneryMeshEntity::GetGeometry() const {
      if(m_ptrGeometry == nullptr) {
         m_ptrGeometry.reset(new SMeshGeometry());
         LoadMeshGeometry(m_strModel, m_fScale, m_vecExcludedMaterials,
                          m_vecKeptMaterials, *m_ptrGeometry);
         if(m_ptrGeometry->IsEmpty()) {
            THROW_ARGOSEXCEPTION("Scenery mesh \"" << GetId() << "\" has no "
                                 "triangles left after loading \"" << m_strModel
                                 << "\"" << (m_vecExcludedMaterials.empty() ? "" :
                                    "; is exclude_material too broad?"));
         }
         LOG << "[INFO] Scenery mesh \"" << GetId() << "\": "
             << m_ptrGeometry->GetTriangleCount() << " triangles from "
             << m_strModel;
         if(m_ptrGeometry->ExcludedTriangles > 0) {
            LOG << " (" << m_ptrGeometry->ExcludedTriangles
                << " excluded across " << m_ptrGeometry->ExcludedMaterials.size()
                << " materials)";
         }
         LOG << std::endl;
      }
      return *m_ptrGeometry;
   }

   /****************************************/
   /****************************************/

   void CSceneryMeshEntity::ReleaseGeometry() {
      m_ptrGeometry.reset();
   }

   /****************************************/
   /****************************************/

   std::string CSceneryMeshEntity::GetGeometryKey() const {
      std::ostringstream cKey;
      cKey << m_strModel << '|' << m_fScale << '|' << m_bDoubleSided;
      for(const std::string& str_pattern : m_vecExcludedMaterials) {
         cKey << "|-" << str_pattern;
      }
      for(const std::string& str_pattern : m_vecKeptMaterials) {
         cKey << "|+" << str_pattern;
      }
      return cKey.str();
   }

   /****************************************/
   /****************************************/

   REGISTER_ENTITY(CSceneryMeshEntity,
                   "scenery_mesh",
                   "Giovanni Beltrame [giovanni.beltrame@polymtl.ca]",
                   "1.0",
                   "Static scenery whose collision geometry is the model's own triangles.",
                   "Places a glTF/GLB model in the arena as immovable geometry. Unlike box\n"
                   "and cylinder proxies, which approximate an environment, this collides\n"
                   "against the real triangles: a building keeps its doorways, a kerb keeps\n"
                   "its height and a street keeps its camber.\n\n"
                   "REQUIRED XML CONFIGURATION\n\n"
                   "  <arena ...>\n"
                   "    ...\n"
                   "    <scenery_mesh id=\"town\" model=\"assets/town.glb\">\n"
                   "      <body position=\"0,0,0\" orientation=\"0,0,90\" />\n"
                   "    </scenery_mesh>\n"
                   "    ...\n"
                   "  </arena>\n\n"
                   "OPTIONAL XML CONFIGURATION\n\n"
                   "'scale' multiplies the model uniformly (default 1).\n\n"
                   "'exclude_material' is a comma-separated list of substrings matched\n"
                   "case-insensitively against material names; matching triangles are left\n"
                   "out of the collision geometry. This matters more than it sounds: game\n"
                   "scenery models foliage, fabric and signage as flat alpha-cut cards that\n"
                   "the renderer looks straight through, and as collision they become\n"
                   "invisible walls. Excluding them is usually the difference between a\n"
                   "drivable street and one full of things a robot cannot see.\n\n"
                   "'include_material' is the same kind of list and overrides the\n"
                   "exclusions. Substring matching over an artist's naming is blunt in both\n"
                   "directions and getting it wrong is quiet: in the Amazon Lumberyard\n"
                   "Bistro, excluding \"leaves\" also removes\n"
                   "Pavement_Cobblestone_Wet_Leaves, which is roadway, and robots fall\n"
                   "through the street; excluding \"foliage\" also removes Foliage_Trunk,\n"
                   "which is a solid tree. Neither can be fixed by tightening the\n"
                   "exclusions, so carve them back out instead:\n\n"
                   "    <scenery_mesh id=\"town\" model=\"assets/town.glb\" scale=\"1.0\"\n"
                   "                  exclude_material=\"foliage,awning,stringlight\"\n"
                   "                  include_material=\"trunk,pavement\">\n"
                   "      <body position=\"0,0,-0.3\" orientation=\"0,0,90\" />\n"
                   "    </scenery_mesh>\n\n"
                   "Check the result rather than trusting the patterns: the entity logs how\n"
                   "many triangles it kept and how many it dropped.\n\n"
                   "'double_sided' (default true) emits every triangle in both windings.\n"
                   "Physics engines treat mesh triangles as one-sided and imported art\n"
                   "assets routinely contain faces wound the wrong way, which become walls\n"
                   "a robot can drive into and not back out of. Turn it off only for a mesh\n"
                   "authored for physics, where it merely doubles the cost.\n\n"
                   "The model is loaded in its own coordinate frame and nothing converts\n"
                   "between glTF's Y-up and the ARGoS Z-up convention, exactly as the\n"
                   "photorealism medium does not: use orientation=\"0,0,90\" (a 90 degree\n"
                   "rotation about x, since the attribute order is z,y,x) to stand a Y-up\n"
                   "asset upright. Passing the same position, orientation and scale here\n"
                   "as in the medium's <prop> is what makes the collision geometry line up\n"
                   "with the geometry that is drawn.\n\n"
                   "Only physics engines that support triangle meshes can take this entity;\n"
                   "at present that is the jolt engine.",
                   "Usable"
      );

   /****************************************/
   /****************************************/

   REGISTER_STANDARD_SPACE_OPERATIONS_ON_COMPOSABLE(CSceneryMeshEntity);

   /****************************************/
   /****************************************/

}
