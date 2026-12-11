// Modèles géométriques du système 5 barres.
// Voir include/five_bars_kinematics/kinematics.hpp pour les conventions.

#include "five_bars_kinematics/kinematics.hpp"

#include <cmath>

namespace five_bars_kinematics
{

std::optional<PenPosition> forwardKinematics(const JointAngles & q, const Geometry & geometry)
{
  // 1. Coudes A2 et A4 (A1 en (0, 0), A5 en (l0, 0))
  const double x2 = geometry.l1 * std::cos(q.q1);
  const double y2 = geometry.l1 * std::sin(q.q1);
  const double x4 = geometry.l0 + geometry.l4 * std::cos(q.q4);
  const double y4 = geometry.l4 * std::sin(q.q4);

  // 2. A3 est à l2 de A2 et à l3 de A4 : intersection de deux cercles.
  //    Pas de solution si les cercles ne se coupent pas.
  const double d = std::hypot(x4 - x2, y4 - y2);
  if (d > geometry.l2 + geometry.l3 || d < std::abs(geometry.l2 - geometry.l3)) {
    return std::nullopt;
  }

  // 3. Projection de A3 sur (A2A4) : a le long de A2A4, h la hauteur (Pythagore)
  const double a = (geometry.l2 * geometry.l2 - geometry.l3 * geometry.l3 + d * d) / (2.0 * d);
  const double h = std::sqrt(geometry.l2 * geometry.l2 - a * a);

  // 4. A3 à gauche de A2->A4 : u le long de A2A4, n = u tourné de +90°
  const double ux = (x4 - x2) / d;
  const double uy = (y4 - y2) / d;
  const double x3 = x2 + a * ux - h * uy;
  const double y3 = y2 + a * uy + h * ux;

  // 5. Stylo décalé de A3 dans le repère de l'avant-bras gauche (u2, v2)
  const double u2x = (x3 - x2) / geometry.l2;
  const double u2y = (y3 - y2) / geometry.l2;
  const double x = x3 + geometry.pen_dx * u2x - geometry.pen_dy * u2y;
  const double y = y3 + geometry.pen_dx * u2y + geometry.pen_dy * u2x;

  return PenPosition{x, y};
}

std::optional<JointAngles> inverseKinematics(const PenPosition & /*p*/, const Geometry & /*geometry*/)
{
  // TODO : implémenter le modèle géométrique inverse.
  return std::nullopt;
}

}  // namespace five_bars_kinematics
