// Gazebo's position controller initializes its reference, not the physical joint coordinate.
// Set the spawn state once so a model at rest starts folded before its first PX4 command.
#include <gz/plugin/RegisterMore.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <sdf/Element.hh>

namespace amphibious
{
class InitialArmPose final : public gz::sim::System, public gz::sim::ISystemConfigure
{
public:
	void Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &config,
		       gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) override
	{
		const gz::sim::Model model(entity);
		const double angle = config->Get<double>("angle");

		for (const char *name : {"left_arm_joint", "right_arm_joint"}) {
			const auto id = model.JointByName(ecm, name);

			if (id != gz::sim::kNullEntity) {
				gz::sim::Joint(id).ResetPosition(ecm, {angle});
			}
		}
	}
};
}
GZ_ADD_PLUGIN(amphibious::InitialArmPose, gz::sim::System, gz::sim::ISystemConfigure)
