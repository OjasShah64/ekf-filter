#ifndef EKF_HPP
#define EKF_HPP

#include <Eigen/Dense>

class EKF {
public:
    EKF();  // Constructor - initialize your state and covariance matrices
    
    // TODO: Add a predict() function - uses motion model (odometry velocity)
    // Hint: void predict(double dt, double vx, double vy);
    void predict(double dt, double vx, double vy){
 // TODO: Add an update() function - corrects state using sensor measurement (IMU yaw)
    void update(double measured_yaw);
    
    // TODO: Add a getter to return current state estimate
    Eigen::Vector3d getState() const {return state_;};
    
private:
    // TODO: Declare state vector (x, y, yaw)
    Eigen::Vector3d state_;
    Eigen::Matrix3d P_;
    Eigen::Matrix3d Q_;
    double R_;
    // TODO: Declare covariance matrix P (3x3)
    // TODO: Declare process noise Q (3x3)
    // TODO: Declare measurement noise R (scalar for yaw measurement)
};

#endif
