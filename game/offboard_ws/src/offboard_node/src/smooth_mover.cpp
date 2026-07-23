/**
 * smooth_mover.cpp - Smooth linear interpolator implementation
 */

#include "offboard_node/smooth_mover.h"
#include <cmath>
#include <algorithm>

SmoothMover::SmoothMover(double speed, double rate)
    : speed_(speed)
    , rate_(rate)
    , step_(speed / rate)
    , target_x_(0.0)
    , target_y_(0.0)
    , target_z_(0.0)
    , target_reached_(true)
{
}

void SmoothMover::setTarget(double x, double y, double z)
{
    target_x_ = x;
    target_y_ = y;
    target_z_ = z;
    target_reached_ = false;
}

void SmoothMover::getTarget(double& x, double& y, double& z) const
{
    x = target_x_;
    y = target_y_;
    z = target_z_;
}

bool SmoothMover::update(double& setpoint_x, double& setpoint_y, double& setpoint_z)
{
    if (target_reached_)
        return true;

    // ---- Z axis (always move directly) ----
    double dz = target_z_ - setpoint_z;
    if (std::abs(dz) > step_)
    {
        setpoint_z += (dz > 0 ? 1.0 : -1.0) * step_;
    }
    else
    {
        setpoint_z = target_z_;
    }

    // ---- XY axis (move toward target) ----
    double dx = target_x_ - setpoint_x;
    double dy = target_y_ - setpoint_y;
    double dist = std::sqrt(dx * dx + dy * dy);

    if (dist > step_)
    {
        // Take one step toward target
        setpoint_x += (dx / dist) * step_;
        setpoint_y += (dy / dist) * step_;
    }
    else
    {
        // Arrived
        setpoint_x = target_x_;
        setpoint_y = target_y_;
    }

    // Check if all axes have reached target
    if (setpoint_x == target_x_ &&
        setpoint_y == target_y_ &&
        setpoint_z == target_z_)
    {
        target_reached_ = true;
    }

    return target_reached_;
}

void SmoothMover::reset(double x, double y, double z)
{
    target_x_ = x;
    target_y_ = y;
    target_z_ = z;
    target_reached_ = true;
}

bool SmoothMover::isTargetReached() const
{
    return target_reached_;
}
