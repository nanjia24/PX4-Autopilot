// Gazebo-only adapter between PX4's 0..1000 ESC channels and the stock motor model.
#include <algorithm>
#include <cmath>
#include <vector>
#include <chrono>
#include <deque>
#include <mutex>

#include <gz/msgs/actuators.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace fpv5
{
class BenchCurve final : public gz::sim::System, public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate
{
public:
	void Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &config,
		       gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) override
	{
		const auto curve = config->Clone();

		for (auto p = curve->GetElement("point"); p; p = p->GetNextElement("point")) {
			points.push_back({p->Get<double>("esc"), p->Get<double>("gf")});
		}

		k = curve->Get<double>("motor_constant");
		delay = std::chrono::milliseconds(curve->Get<int>("command_delay_ms", 0).first);
		const std::string prefix = "/" + gz::sim::Model(entity).Name(ecm) + "/command/";
		output = node.Advertise<gz::msgs::Actuators>(prefix + "bench_motor_speed");
		node.Subscribe(prefix + "motor_speed", &BenchCurve::OnCommand, this);
	}

	void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &) override
	{
		if (delay.count() == 0 || info.paused) { return; }

		if (info.dt.count() < 0) { queue.clear(); }

		{
			std::lock_guard<std::mutex> lock(mutex);

			if (pending) {
				queue.emplace_back(info.simTime + delay, latest);
				pending = false;
			}
		}

		while (!queue.empty() && queue.front().first <= info.simTime) {
			output.Publish(queue.front().second);
			queue.pop_front();
		}
	}
private:
	struct Point { double esc, gf; };

	double Speed(double esc) const
	{
		if (esc <= 0) { return 0; }

		auto hi = std::lower_bound(points.begin(), points.end(), esc,
		[](const Point & p, double value) { return p.esc < value; });
		double gf;

		if (hi == points.begin()) {
			// No bench data below 40%. Assume speed proportional to ESC command down to zero.
			const double ratio = esc / hi->esc;
			gf = hi->gf * ratio * ratio;

		} else if (hi == points.end()) {
			gf = points.back().gf;

		} else {
			const auto &lo = *(hi - 1);
			gf = lo.gf + (hi->gf - lo.gf) * (esc - lo.esc) / (hi->esc - lo.esc);
		}

		return std::sqrt(gf * 0.00980665 / k);
	}

	void OnCommand(const gz::msgs::Actuators &input)
	{
		auto message = input;

		for (auto &esc : *message.mutable_velocity()) { esc = Speed(esc); }

		if (delay.count() == 0) {
			output.Publish(message);

		} else {
			std::lock_guard<std::mutex> lock(mutex);
			latest = message;
			pending = true;
		}
	}

	std::chrono::milliseconds delay{};
	std::deque<std::pair<std::chrono::steady_clock::duration, gz::msgs::Actuators>> queue;
	std::mutex mutex;
	gz::msgs::Actuators latest;
	bool pending{};
	std::vector<Point> points;
	double k{};
	gz::transport::Node::Publisher output;
	gz::transport::Node node;
};
}
GZ_ADD_PLUGIN(fpv5::BenchCurve, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)
