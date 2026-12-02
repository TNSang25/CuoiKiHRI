// MP-TEB (CuoiKiHRI addition): priority-side term of Canh, HoangVan & Chong, "Enhancing Social
// Robot Navigation with Integrated Motion Prediction and Trajectory Planning in Dynamic Human
// Environments" (ICCAS 2024), Eq. (7):
//   e_pri = cos(theta_r) (y_obs - y_r) - sin(theta_r) (x_obs - x_r)
// i.e. the lateral offset of the (predicted) person in the robot frame at the time the band
// pose is reached, positive when the person is on the robot's left. With right-hand traffic the
// robot keeps right, so a person passing on the robot's right (e_pri < 0) is penalised, but only
// while the person is closer than obstacles.priority_side_distance. Weight:
// optim.weight_priority_side (0 disables the edge).
#ifndef EDGE_PRIORITY_SIDE_H
#define EDGE_PRIORITY_SIDE_H

#include <cmath>

#include "teb_local_planner/g2o_types/base_teb_edges.h"
#include "teb_local_planner/g2o_types/penalties.h"
#include "teb_local_planner/g2o_types/vertex_pose.h"
#include "teb_local_planner/obstacles.h"
#include "teb_local_planner/teb_config.h"

namespace teb_local_planner
{

class EdgePrioritySide : public BaseTebUnaryEdge<1, const Obstacle*, VertexPose>
{
public:
  explicit EdgePrioritySide(double t = 0.0) : t_(t) {}

  void computeError()
  {
    TEB_ASSERT_MSG(cfg_ && _measurement, "You must call setParameters() on EdgePrioritySide()");
    const VertexPose* bandpt = static_cast<const VertexPose*>(_vertices[0]);
    Eigen::Vector2d person;
    _measurement->predictCentroidConstantVelocity(t_, person);   // predicted trajectory if any
    const Eigen::Vector2d d = person - bandpt->position();
    if (d.norm() > cfg_->obstacles.priority_side_distance)
    {
      _error[0] = 0.0;
      return;
    }
    const double theta = bandpt->theta();
    const double e_pri = std::cos(theta) * d.y() - std::sin(theta) * d.x();
    _error[0] = penaltyBoundFromBelow(e_pri, 0.0, 0.0);   // > 0 when the person is on the right
    TEB_ASSERT_MSG(std::isfinite(_error[0]), "EdgePrioritySide::computeError() _error[0]=%f\n", _error[0]);
  }

  void setParameters(const TebConfig& cfg, const Obstacle* obstacle)
  {
    cfg_ = &cfg;
    _measurement = obstacle;
  }

protected:
  double t_;   //!< Estimated time until the band pose is reached

public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

}  // namespace teb_local_planner

#endif  // EDGE_PRIORITY_SIDE_H
