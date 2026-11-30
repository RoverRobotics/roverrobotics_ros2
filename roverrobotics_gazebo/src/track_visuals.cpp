// Gazebo Harmonic (gz-sim 8) system: moving tread lugs on the Rover Pro tracks (visual only).
//
// The simulated Pro drives on rows of driven rollers (no belt), so the track meshes stand still.
// This system adds small lug visuals to each belt and moves them along the belt outline by the belt
// travel measured from the belt's roller joints (joint position change x roller radius, averaged over
// the rollers). The lugs therefore follow the actual (simulated) track speed: per side, reversing,
// slipping, stopping. They are visuals only: no links, joints, collisions or mass, so physics and the
// robot description used by robot_state_publisher are untouched.
//
// SDF (inside the model):
//   <plugin filename="rover_track_visuals" name="roverrobotics_gazebo::TrackVisuals">
//     <update_rate>60</update_rate>          lug pose updates per sim second (belt travel is
//                                            accumulated every step)
//     <lug_pitch>0.035</lug_pitch>           nominal lug spacing along the belt [m]
//     <lug_length>0.010</lug_length>         along the belt [m]
//     <lug_height>0.006</lug_height>         normal to the belt [m]
//     <lug_proud>0.002</lug_proud>           how far the lug's outer face stands above the outline [m]
//     <lug_overhang>0.003</lug_overhang>     lug wider than the belt by this much on each side [m]
//     <color>0.32 0.32 0.32 1</color>
//     <debug_topic>/rover_pro/sim/track_lugs</debug_topic>   optional gz.msgs.Double_V per update:
//                                            for each belt in order, travel [m] and speed [m/s]
//     <belt>                                 one per belt; outline = convex hull of the pulleys
//       <link>left_track_link</link>
//       <y>0</y> <width>0.044</width>         belt centre (link y) and width
//       <pulley>-0.142 0 0.078</pulley>      x z radius in the link frame (two or more)
//       <pulley>0.142 0 0.078</pulley>
//       <roller joint="left_track_roller_0_joint" radius="0.078"/>   joints that give the belt speed
//     </belt>
//   </plugin>
//
// Direction: a positive roller joint speed turns the roller about the link +y axis (top moving +x),
// which drives the robot forward; the lugs circulate the same way.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector2.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/double_v.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/SdfEntityCreator.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/Pose.hh>
#include <sdf/Box.hh>
#include <sdf/Geometry.hh>
#include <sdf/Material.hh>
#include <sdf/Visual.hh>
#include <gz/transport/Node.hh>

namespace roverrobotics_gazebo
{
using gz::math::Vector2d;

struct Roller
{
  std::string name;
  double radius{0.0};
  gz::sim::Entity joint{gz::sim::kNullEntity};
  double last{0.0};
  bool hasLast{false};
};

struct Belt
{
  std::string link;
  double y{0.0};
  double width{0.0};
  std::vector<gz::math::Vector3d> pulleys;   // x, z, r
  std::vector<Roller> rollers;
  // outline polyline in (x, z), closed, in the drive direction; cumulative length per vertex
  std::vector<Vector2d> pts;
  std::vector<double> cum;
  double length{0.0};
  double travel{0.0};     // belt travel [m], wrapped to [0, length)
  double total{0.0};      // unwrapped travel [m]
  double totalAtWrite{0.0};
  std::vector<gz::sim::Entity> lugs;
};

class TrackVisuals : public gz::sim::System,
                     public gz::sim::ISystemConfigure,
                     public gz::sim::ISystemPreUpdate
{
public:
  void Configure(const gz::sim::Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &, gz::sim::EventManager &_eventMgr) override
  {
    this->model = gz::sim::Model(_entity);
    this->eventMgr = &_eventMgr;
    auto get = [&](const char *key, double def) {
      return _sdf->HasElement(key) ? _sdf->Get<double>(key) : def;
    };
    const double rate = get("update_rate", 60.0);
    this->period = rate > 0 ? std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                  std::chrono::duration<double>(1.0 / rate))
                            : std::chrono::steady_clock::duration::zero();
    this->pitch = get("lug_pitch", 0.035);
    this->lugLen = get("lug_length", 0.010);
    this->lugH = get("lug_height", 0.006);
    this->proud = get("lug_proud", 0.002);
    this->overhang = get("lug_overhang", 0.003);
    if (_sdf->HasElement("color"))
      this->color = _sdf->Get<gz::math::Color>("color");
    if (_sdf->HasElement("debug_topic"))
      this->debugPub = this->node.Advertise<gz::msgs::Double_V>(_sdf->Get<std::string>("debug_topic"));

    auto sdfMut = std::const_pointer_cast<sdf::Element>(_sdf);
    for (auto b = sdfMut->FindElement("belt"); b; b = b->GetNextElement("belt")) {
      Belt belt;
      belt.link = b->Get<std::string>("link");
      belt.y = b->HasElement("y") ? b->Get<double>("y") : 0.0;
      belt.width = b->HasElement("width") ? b->Get<double>("width") : 0.04;
      for (auto p = b->FindElement("pulley"); p; p = p->GetNextElement("pulley"))
        belt.pulleys.push_back(p->Get<gz::math::Vector3d>());
      for (auto r = b->FindElement("roller"); r; r = r->GetNextElement("roller")) {
        Roller roller;
        auto j = r->GetAttribute("joint");
        auto rad = r->GetAttribute("radius");
        if (!j || !rad) continue;
        roller.name = j->GetAsString();
        roller.radius = std::stod(rad->GetAsString());
        belt.rollers.push_back(roller);
      }
      if (belt.pulleys.size() < 2 || belt.rollers.empty()) {
        gzerr << "TrackVisuals: belt on [" << belt.link << "] needs two pulleys and a roller; skipped\n";
        continue;
      }
      BuildOutline(belt);
      this->belts.push_back(std::move(belt));
    }
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->ready) {
      this->ready = this->Setup(_ecm);
      if (!this->ready) return;
    }
    if (_info.paused) return;

    // belt travel from the roller joints (every step, so the lugs never skip)
    for (auto &belt : this->belts) {
      double sum = 0.0;
      int n = 0;
      for (auto &r : belt.rollers) {
        auto *pos = _ecm.Component<gz::sim::components::JointPosition>(r.joint);
        if (!pos || pos->Data().empty()) continue;
        const double q = pos->Data()[0];
        if (r.hasLast) {
          const double d = std::remainder(q - r.last, 2.0 * GZ_PI);   // robust to wrapped angles
          sum += d * r.radius;
          ++n;
        }
        r.last = q;
        r.hasLast = true;
      }
      if (n > 0) {
        belt.total += sum / n;
        belt.travel = std::fmod(belt.travel + sum / n, belt.length);
        if (belt.travel < 0) belt.travel += belt.length;
      }
    }

    const auto since = _info.simTime - this->lastWrite;
    if (this->wrote && since < this->period) return;
    const double dt = std::chrono::duration<double>(since).count();
    gz::msgs::Double_V dbg;
    for (auto &belt : this->belts) {
      this->PlaceLugs(belt, _ecm);
      dbg.add_data(belt.travel);
      dbg.add_data(this->wrote && dt > 0 ? (belt.total - belt.totalAtWrite) / dt : 0.0);
      belt.totalAtWrite = belt.total;
    }
    this->wrote = true;
    this->lastWrite = _info.simTime;
    if (this->debugPub) this->debugPub.Publish(dbg);
  }

private:
  static double Cross(const Vector2d &o, const Vector2d &a, const Vector2d &b)
  {
    return (a.X() - o.X()) * (b.Y() - o.Y()) - (a.Y() - o.Y()) * (b.X() - o.X());
  }

  // Belt outline: convex hull of the pulley circles (sampled every 1 deg), ordered clockwise in
  // (x, z), i.e. the way the belt runs when the rollers turn positive about +y (top moves +x).
  static void BuildOutline(Belt &_belt)
  {
    std::vector<Vector2d> s;
    for (const auto &p : _belt.pulleys)
      for (int i = 0; i < 360; ++i) {
        const double a = i * GZ_PI / 180.0;
        s.emplace_back(p.X() + p.Z() * std::cos(a), p.Y() + p.Z() * std::sin(a));
      }
    std::sort(s.begin(), s.end(), [](const Vector2d &a, const Vector2d &b) {
      return a.X() < b.X() || (a.X() == b.X() && a.Y() < b.Y());
    });
    std::vector<Vector2d> h(2 * s.size());
    size_t k = 0;
    for (size_t i = 0; i < s.size(); ++i) {   // monotone chain, counter-clockwise
      while (k >= 2 && Cross(h[k - 2], h[k - 1], s[i]) <= 0) --k;
      h[k++] = s[i];
    }
    for (size_t i = s.size() - 1, t = k + 1; i > 0; --i) {
      while (k >= t && Cross(h[k - 2], h[k - 1], s[i - 1]) <= 0) --k;
      h[k++] = s[i - 1];
    }
    h.resize(k - 1);
    std::reverse(h.begin(), h.end());         // clockwise
    _belt.pts = h;
    _belt.cum.assign(h.size() + 1, 0.0);
    for (size_t i = 0; i < h.size(); ++i)
      _belt.cum[i + 1] = _belt.cum[i] + h[i].Distance(h[(i + 1) % h.size()]);
    _belt.length = _belt.cum.back();
  }

  bool Setup(gz::sim::EntityComponentManager &_ecm)
  {
    gz::sim::SdfEntityCreator creator(_ecm, *this->eventMgr);
    for (auto &belt : this->belts) {
      const auto link = this->model.LinkByName(_ecm, belt.link);
      if (link == gz::sim::kNullEntity) return false;   // not created yet, try next step
      for (auto &r : belt.rollers) {
        r.joint = this->model.JointByName(_ecm, r.name);
        if (r.joint == gz::sim::kNullEntity) {
          gzerr << "TrackVisuals: joint [" << r.name << "] not found\n";
          return false;
        }
        if (!_ecm.Component<gz::sim::components::JointPosition>(r.joint))
          _ecm.CreateComponent(r.joint, gz::sim::components::JointPosition());
      }
      const int n = std::max(3, static_cast<int>(std::lround(belt.length / this->pitch)));
      for (int i = 0; i < n; ++i) {
        sdf::Box box;
        box.SetSize({this->lugLen, belt.width + 2 * this->overhang, this->lugH});
        sdf::Geometry geom;
        geom.SetType(sdf::GeometryType::BOX);
        geom.SetBoxShape(box);
        sdf::Material mat;
        mat.SetAmbient(this->color);
        mat.SetDiffuse(this->color);
        mat.SetSpecular({0.1, 0.1, 0.1, 1});
        sdf::Visual vis;
        vis.SetName(belt.link + "_lug_" + std::to_string(i));
        vis.SetGeom(geom);
        vis.SetMaterial(mat);
        vis.SetCastShadows(false);
        const auto e = creator.CreateEntities(&vis);
        creator.SetParent(e, link);
        belt.lugs.push_back(e);
      }
      gzmsg << "TrackVisuals: " << n << " lugs on [" << belt.link << "], belt " << belt.length
            << " m, speed from " << belt.rollers.size() << " roller joints\n";
    }
    return true;
  }

  void PlaceLugs(Belt &_belt, gz::sim::EntityComponentManager &_ecm)
  {
    const size_t n = _belt.lugs.size();
    const size_t m = _belt.pts.size();
    for (size_t i = 0; i < n; ++i) {
      double s = std::fmod(_belt.travel + _belt.length * i / n, _belt.length);
      const auto it = std::upper_bound(_belt.cum.begin(), _belt.cum.end(), s);
      const size_t j = std::min<size_t>(m - 1, std::max<ptrdiff_t>(0, it - _belt.cum.begin() - 1));
      const Vector2d &a = _belt.pts[j];
      const Vector2d &b = _belt.pts[(j + 1) % m];
      const double seg = _belt.cum[j + 1] - _belt.cum[j];
      const double f = seg > 0 ? (s - _belt.cum[j]) / seg : 0.0;
      Vector2d t = b - a;
      t.Normalize();
      const Vector2d nrm(-t.Y(), t.X());   // outward for a clockwise outline
      const Vector2d c = a + (b - a) * f + nrm * (this->proud - this->lugH / 2);
      const gz::math::Pose3d pose(c.X(), _belt.y, c.Y(), 0, std::atan2(-t.Y(), t.X()), 0);
      _ecm.SetComponentData<gz::sim::components::Pose>(_belt.lugs[i], pose);
      _ecm.SetChanged(_belt.lugs[i], gz::sim::components::Pose::typeId,
                      gz::sim::ComponentState::PeriodicChange);
    }
  }

  gz::sim::Model model{gz::sim::kNullEntity};
  gz::sim::EventManager *eventMgr{nullptr};
  std::vector<Belt> belts;
  bool ready{false};
  bool wrote{false};
  gz::transport::Node node;
  gz::transport::Node::Publisher debugPub;
  std::chrono::steady_clock::duration period{};
  std::chrono::steady_clock::duration lastWrite{0};
  double pitch{0.035}, lugLen{0.010}, lugH{0.006}, proud{0.002}, overhang{0.003};
  gz::math::Color color{0.32, 0.32, 0.32, 1.0};
};
}  // namespace roverrobotics_gazebo

GZ_ADD_PLUGIN(roverrobotics_gazebo::TrackVisuals, gz::sim::System,
              roverrobotics_gazebo::TrackVisuals::ISystemConfigure,
              roverrobotics_gazebo::TrackVisuals::ISystemPreUpdate)
