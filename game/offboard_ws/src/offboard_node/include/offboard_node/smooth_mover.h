/**
 * smooth_mover.h - Smooth linear interpolator for setpoint movement
 *
 * Moves from current position to target at a constant speed,
 * producing smooth setpoint transitions.
 */

#ifndef SMOOTH_MOVER_H
#define SMOOTH_MOVER_H

class SmoothMover
{
public:
    /**
     * @param speed  Movement speed (m/s)
     * @param rate   Update rate (Hz)
     */
    SmoothMover(double speed, double rate);

    /** Set a new target position */
    void setTarget(double x, double y, double z);

    /** Get current target (the final destination) */
    void getTarget(double& x, double& y, double& z) const;

    /**
     * Update: take one step toward the target.
     * Call this at the configured rate.
     * @param[in,out] setpoint_x  Current setpoint X (will be updated)
     * @param[in,out] setpoint_y  Current setpoint Y (will be updated)
     * @param[in,out] setpoint_z  Current setpoint Z (will be updated)
     * @return true if the target has been reached
     */
    bool update(double& setpoint_x, double& setpoint_y, double& setpoint_z);

    /** Reset current position to a new starting point */
    void reset(double x, double y, double z);

    /** Check if target is reached */
    bool isTargetReached() const;

private:
    double speed_;       // m/s
    double rate_;        // Hz
    double step_;        // m per step = speed / rate

    double target_x_;
    double target_y_;
    double target_z_;

    bool target_reached_;
};

#endif // SMOOTH_MOVER_H
