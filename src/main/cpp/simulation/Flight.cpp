#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "simulation/SimArena.h"

namespace simulation {
using namespace wpi::math;
using wpi::units::meter_t;

void SimArena::AddTarget(const ScoreTarget& target) {
  RequireRunning();
  _targets.push_back(target);
}

void SimArena::Score(GamePiece& piece, ScoreTarget& target) {
  piece.owner = {};
  piece.velocity = {};
  piece.state = PieceState::Scored;
  switch (target.disposition) {
    case Disposition::RetainAtSlot:
      target.occupied = true;
      piece.pose = target.pose;
      break;
    case Disposition::RelocateToPose:
      piece.pose = target.collection;
      break;
    case Disposition::Remove:
      piece.state = PieceState::Removed;
      break;
  }
  ++_score;
  RecordEvent("Scored " + piece.type.name);
}

bool SimArena::Place(BodyHandle robot, std::string_view name, const Pose3d& release) {
  auto* piece = FindHeld(robot, name);
  if (!piece)
    return false;
  for (auto& target : _targets) {
    if (target.opening || target.name != name)
      continue;
    const auto error = release.RelativeTo(target.pose);
    if (!(error.Translation().Norm() <= 0.05_m && error.Rotation().Angle() <= 10_deg))
      continue;
    if (target.occupied) {
      RecordEvent("Occupied " + target.name);
      return false;
    }
    Score(*piece, target);
    return true;
  }
  return false;
}

bool SimArena::Launch(
  BodyHandle robot, std::string_view name, const Pose3d& pose, FlightVelocity velocity) {
  auto* piece = FindHeld(robot, name);
  if (!piece)
    return false;
  for (double v : {pose.X().value(), pose.Y().value(), pose.Z().value(), velocity.x.value(),
         velocity.y.value(), velocity.z.value()})
    if (!std::isfinite(v))
      throw std::invalid_argument("Invalid flight");
  if (pose.Z() < GetSurfaceHeight(pose.ToPose2d().Translation()) + piece->type.height / 2)
    return false;
  piece->launchBody = robot;
  piece->owner = {};
  piece->pose = pose;
  piece->velocity = velocity;
  piece->state = PieceState::Airborne;
  RecordEvent("Launched " + piece->type.name);
  return true;
}

namespace {
// Times within this tick in seconds. Intersect the horizontal sweep with each vertical crossing.
constexpr double G = 9.80665;
constexpr double DT = SimArena::ROBOT_PERIOD.value();
struct Window {
  double first = 0, last = DT;
  void Clip(double x, double v, double half) {
    if (v == 0) {
      if (std::abs(x) > half)
        last = -1;
      return;
    }
    double a = (-half - x) / v, b = (half - x) / v;
    first = std::max(first, std::min(a, b));
    last = std::min(last, std::max(a, b));
  }
};

struct Arc {
  double z, v;
  double Height(double t) const { return z + v * t - G * t * t / 2; }
  double Crossing(double h, bool falling) const {
    const double d = v * v + 2 * G * (z - h);
    if (d < 0)
      return INFINITY;
    return (v + (falling ? 1 : -1) * std::sqrt(d)) / G;
  }
  double Contact(Window range, double low, double high) const {
    if (range.first > range.last)
      return INFINITY;
    const double start = Height(range.first);
    if (start >= low && start <= high)
      return range.first;
    const double t = start < low ? Crossing(low, false) : Crossing(high, true);
    return t >= range.first && t <= range.last + 1e-12 ? t : INFINITY;
  }
};

// A swept disk against a box covers two strips and four rounded corners.
double FindContact(const GamePiece& piece, const Obstacle& obstacle, const Arc& arc) {
  const auto& pose = obstacle.pose;
  const auto relative = piece.pose.ToPose2d().RelativeTo(pose);
  const double x = relative.X().value(), y = relative.Y().value();
  const double c = pose.Rotation().Cos(), s = pose.Rotation().Sin();
  const double dx = piece.velocity.x.value() - obstacle.vx,
               dy = piece.velocity.y.value() - obstacle.vy;
  const double vx = c * dx + s * dy, vy = c * dy - s * dx;
  const double r = piece.type.radius.value();
  const double low = obstacle.bottom - piece.type.height.value() / 2,
               high = obstacle.top + piece.type.height.value() / 2;
  double first = INFINITY;
  auto disk = [&](double px, double py, double radius) {
    const double a = vx * vx + vy * vy, b = px * vx + py * vy,
                 k = px * px + py * py - radius * radius;
    Window range;
    if (a == 0) {
      if (k > 0)
        return;
    } else {
      const double d = b * b - a * k;
      if (d < 0)
        return;
      range.first = std::max(0., (-b - std::sqrt(d)) / a);
      range.last = std::min(DT, (-b + std::sqrt(d)) / a);
    }
    first = std::min(first, arc.Contact(range, low, high));
  };
  if (auto* box = std::get_if<BoxFootprint>(&obstacle.shape)) {
    const double a = box->length.value() / 2, b = box->width.value() / 2;
    for (bool horizontal : {true, false}) {
      Window range;
      range.Clip(x, vx, horizontal ? a + r : a);
      range.Clip(y, vy, horizontal ? b : b + r);
      first = std::min(first, arc.Contact(range, low, high));
    }
    for (double u : {-a, a})
      for (double v : {-b, b})
        disk(x - u, y - v, r);
  } else
    disk(x, y, r + std::get<CircleFootprint>(obstacle.shape).radius.value());
  return first;
}
}  // namespace

void SimArena::AdvanceFlight(
  GamePiece& piece, std::span<const Obstacle> obstacles, const std::optional<FieldBounds>& bounds) {
  const auto& pose = piece.pose;
  const auto v = piece.velocity;
  const double x = pose.X().value(), y = pose.Y().value(), vx = v.x.value(), vy = v.y.value();
  const Arc arc{pose.Z().value(), v.z.value()};
  double time = arc.Crossing(piece.type.height.value() / 2, true);
  std::string_view reason = "Landed";
  const double r = piece.type.radius.value();
  if (bounds) {
    Window field;
    auto clip = [&](double p, double speed, double lo, double hi) {
      if (p < lo + r || p > hi - r)
        field.last = 0;
      else
        field.Clip(p - (lo + hi) / 2, speed, (hi - lo) / 2 - r);
    };
    field.last = INFINITY;
    clip(x, vx, bounds->minimum.X().value(), bounds->maximum.X().value());
    clip(y, vy, bounds->minimum.Y().value(), bounds->maximum.Y().value());
    if (field.last < time) {
      time = field.last;
      reason = "Boundary";
    }
  }
  for (const auto& obstacle : obstacles) {
    if (obstacle.body == piece.launchBody) {
      // Permit egress through the launcher's body envelope, then restore self contact.
      const double extent = std::visit(
                              [](const auto& shape) {
                                if constexpr (requires { shape.radius; })
                                  return shape.radius.value();
                                else
                                  return std::hypot(shape.length.value(), shape.width.value()) / 2;
                              },
                              obstacle.shape) +
                            piece.type.radius.value();
      if (piece.pose.ToPose2d().Translation().Distance(obstacle.pose.Translation()).value() <=
          extent)
        continue;
      piece.launchBody = {};
    }
    const double hit = FindContact(piece, obstacle, arc);
    if (hit < time) {
      time = hit;
      reason = "Impact";
    }
  }
  // Sample the swept path, then refine the first crossing of a raised surface.
  const double end = std::min(DT, time);
  constexpr double SAMPLE_SPACING = .025;
  constexpr int MAX_SAMPLES = 2048;
  const int samples =
    static_cast<int>(std::clamp(std::ceil(std::hypot(vx, vy) * end / SAMPLE_SPACING),
      static_cast<double>(PHYSICS_SUBSTEPS), static_cast<double>(MAX_SAMPLES)));
  auto clearance = [&](double t) {
    return arc.Height(t) - piece.type.height.value() / 2 -
           GetSurfaceHeight({meter_t{x + vx * t}, meter_t{y + vy * t}}).value();
  };
  double previous = 0;
  for (int sample = 1; sample <= samples; ++sample) {
    const double next = end * sample / samples;
    if (clearance(next) <= 0) {
      double low = previous, high = next;
      for (int i = 0; i < 16; ++i) {
        const double middle = (low + high) / 2;
        if (clearance(middle) > 0)
          low = middle;
        else
          high = middle;
      }
      if (high < time) {
        time = high;
        reason = "Landed";
      }
      break;
    }
    previous = next;
  }
  ScoreTarget* score = nullptr;
  for (auto& target : _targets) {
    if (!target.opening || target.occupied || target.name != piece.type.name)
      continue;
    const double t = arc.Crossing(target.pose.Z().value(), true);
    if (t < 0 || t > DT || t >= time)
      continue;
    if (std::abs(x + vx * t - target.pose.X().value()) + r <= target.opening->length.value() / 2 &&
        std::abs(y + vy * t - target.pose.Y().value()) + r <= target.opening->width.value() / 2) {
      time = t;
      score = &target;
    }
  }
  if (score) {
    Score(piece, *score);
    return;
  }
  if (time > DT) {
    piece.pose =
      Pose3d{meter_t{x + vx * DT}, meter_t{y + vy * DT}, meter_t{arc.Height(DT)}, pose.Rotation()};
    piece.velocity.z -= wpi::units::meters_per_second_t{G * DT};
    return;
  }
  auto landing = FindLanding(piece.type.radius, x + vx * time, y + vy * time);
  Ground(piece, landing, {});
  RecordEvent(std::string{reason} + " " + piece.type.name);
}
}  // namespace simulation
