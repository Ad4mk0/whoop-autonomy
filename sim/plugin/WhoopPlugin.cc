// Connects a Gazebo model to Betaflight SITL.
//
// Every physics step: read the drone's motion, send it to Betaflight as IMU
// data (UDP 9003), take the newest motor commands (UDP 9002) and apply thrust,
// reaction torque and drag. Packet layouts match betaflight 2026.12.2,
// src/platform/SIMULATOR/target/SITL/target.h.
//
// The two run in lockstep (see betaflight-lockstep.patch): each step waits for
// Betaflight's answer to the previous one, so a busy computer slows the
// simulation down but never changes how the drone flies.

#include <arpa/inet.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <random>

#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>

using namespace gz;
using math::Vector3d;

struct FdmPacket
{
  double timestamp;
  double gyro[3];         // rad/s, forward-right-down
  double accel[3];        // m/s^2 specific force, forward-right-down
  double quat[4];         // w, x, y, z
  double velocity[3];     // m/s, east-north-up
  double position[3];     // longitude, latitude, altitude
  double pressure;
};

struct MotorPacket { float speed[4]; };

class WhoopPlugin : public sim::System,
                    public sim::ISystemConfigure,
                    public sim::ISystemPreUpdate,
                    public sim::ISystemPostUpdate
{
 public:
  ~WhoopPlugin() override { if (fd_ >= 0) close(fd_); }

  void Configure(const sim::Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
                 sim::EntityComponentManager &_ecm, sim::EventManager &) override
  {
    auto get = [&](const char *k, double d) { return _sdf->Get<double>(k, d).first; };
    arm_ = get("wheelbase", 0.08) / 2 * std::sqrt(0.5);
    maxThrust_ = get("max_thrust_per_motor", 0.65);
    tau_ = get("motor_time_constant", 0.025);
    torqueRatio_ = get("torque_ratio", 0.006);
    linearDrag_ = get("linear_drag", 0.02);
    quadDrag_ = get("quadratic_drag", 0.003);
    gyroNoise_ = get("gyro_noise", 0.005);
    accelNoise_ = get("accel_noise", 0.1);

    link_ = sim::Link(sim::Model(_entity).LinkByName(_ecm, "base"));
    link_.EnableVelocityChecks(_ecm);
    link_.EnableAccelerationChecks(_ecm);

    fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    fcntl(fd_, F_SETFL, O_NONBLOCK);
    sockaddr_in me{};
    me.sin_family = AF_INET;
    me.sin_port = htons(9002);
    me.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(fd_, reinterpret_cast<sockaddr *>(&me), sizeof me) != 0)
      gzerr << "WhoopPlugin: cannot bind UDP 9002" << std::endl;
    fc_ = me;
    fc_.sin_port = htons(9003);
  }

  void PreUpdate(const sim::UpdateInfo &_info, sim::EntityComponentManager &_ecm) override
  {
    if (_info.paused) return;
    const double dt = std::chrono::duration<double>(_info.dt).count();
    const double now = std::chrono::duration<double>(_info.simTime).count();

    if (lockstep_)
    {
      pollfd pf{fd_, POLLIN, 0};
      if (poll(&pf, 1, 300) <= 0) lockstep_ = false;   // do not hang without Betaflight
    }
    if (ReceiveMotors()) { lockstep_ = true; lastMotor_ = now; }
    if (now - lastMotor_ > 0.25) command_.fill(0);     // Betaflight is gone

    const auto pose = link_.WorldPose(_ecm);
    const auto vel = link_.WorldLinearVelocity(_ecm);
    if (!pose || !vel) return;

    // Betaflight order: rear right, front right, rear left, front left.
    static const double X[4] = {-1, 1, -1, 1}, Y[4] = {-1, -1, 1, 1};
    static const double YAW[4] = {1, -1, -1, 1};       // reaction, props in
    double thrust = 0;
    Vector3d torque;
    for (int i = 0; i < 4; ++i)
    {
      speed_[i] += (command_[i] - speed_[i]) * std::min(1.0, dt / tau_);
      const double f = maxThrust_ * speed_[i] * speed_[i];
      thrust += f;
      torque += Vector3d(Y[i] * arm_ * f, -X[i] * arm_ * f, YAW[i] * torqueRatio_ * f);
    }
    const Vector3d drag = -*vel * (linearDrag_ * std::sqrt(thrust / (4 * maxThrust_))
                                   + quadDrag_ * vel->Length());
    link_.AddWorldWrench(_ecm, pose->Rot().RotateVector({0, 0, thrust}) + drag,
                         pose->Rot().RotateVector(torque));
  }

  void PostUpdate(const sim::UpdateInfo &_info, const sim::EntityComponentManager &_ecm) override
  {
    if (_info.paused) return;
    const auto pose = link_.WorldPose(_ecm);
    const auto vel = link_.WorldLinearVelocity(_ecm);
    const auto rate = link_.WorldAngularVelocity(_ecm);
    const auto acc = link_.WorldLinearAcceleration(_ecm);
    if (!pose || !vel || !rate || !acc) return;

    const auto q = pose->Rot();
    const Vector3d w = q.RotateVectorReverse(*rate) + Noise(gyroNoise_);
    const Vector3d f = q.RotateVectorReverse(*acc + Vector3d(0, 0, 9.80665)) + Noise(accelNoise_);

    ReceiveMotors();                                   // anything left is an old answer
    FdmPacket s{};
    s.timestamp = std::chrono::duration<double>(_info.simTime).count();
    s.gyro[0] = w.X();  s.gyro[1] = -w.Y();  s.gyro[2] = -w.Z();
    s.accel[0] = f.X(); s.accel[1] = -f.Y(); s.accel[2] = -f.Z();
    s.quat[0] = q.W(); s.quat[1] = q.X(); s.quat[2] = -q.Y(); s.quat[3] = -q.Z();
    s.velocity[0] = vel->X(); s.velocity[1] = vel->Y(); s.velocity[2] = vel->Z();
    s.position[0] = s.position[1] = 999;               // out of range: no GPS fix
    s.position[2] = pose->Pos().Z();
    s.pressure = 101325;
    sendto(fd_, &s, sizeof s, 0, reinterpret_cast<sockaddr *>(&fc_), sizeof fc_);
  }

 private:
  bool ReceiveMotors()
  {
    bool any = false;
    MotorPacket p;
    while (recv(fd_, &p, sizeof p, 0) == sizeof p)
    {
      for (int i = 0; i < 4; ++i)
        command_[i] = std::isfinite(p.speed[i]) ? std::clamp<double>(p.speed[i], 0, 1) : 0;
      any = true;
    }
    return any;
  }

  Vector3d Noise(double _sd)
  {
    std::normal_distribution<double> n(0, _sd);
    return {n(rng_), n(rng_), n(rng_)};
  }

  sim::Link link_{sim::kNullEntity};
  int fd_{-1};
  bool lockstep_{false};
  sockaddr_in fc_{};
  std::array<double, 4> command_{}, speed_{};
  double lastMotor_{-1};
  double arm_, maxThrust_, tau_, torqueRatio_, linearDrag_, quadDrag_, gyroNoise_, accelNoise_;
  std::mt19937 rng_{1};
};

GZ_ADD_PLUGIN(WhoopPlugin, sim::System, sim::ISystemConfigure,
              sim::ISystemPreUpdate, sim::ISystemPostUpdate)
