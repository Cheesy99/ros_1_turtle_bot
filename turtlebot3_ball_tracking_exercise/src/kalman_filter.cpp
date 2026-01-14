#include <turtlebot3_ball_tracking_exercise/kalman_filter.h>



namespace turtlebot3
{
KalmanFilter::KalmanFilter(BallModel::Ptr ball_model)
  : ball_model_(ball_model)
{
  initKalman();
  updateMeasurement(ball_model->getLastDetectedPosition(), ball_model->getLastObservationTimestamp());
  resetState();
}

KalmanFilter::KalmanFilter()
{

}

KalmanFilter::~KalmanFilter()
{
}

void KalmanFilter::resetState()
{
  state_.at<float>(0) = measurement_.at<float>(0);
  state_.at<float>(1) = measurement_.at<float>(1);
  state_.at<float>(2) = measurement_.at<float>(2);
  state_.at<float>(3) = 0.0f;
  state_.at<float>(4) = 0.0f;
  state_.at<float>(5) = 0.0f;
  kf_.statePost = state_;
}

void KalmanFilter::updateMeasurement(const cv::Point3d& position, const ros::Time& stamp)
{
  /// | Implement your code here |
  /// v                          v

  

  /// ^                          ^
  /// | -------- End ----------- |

  ball_model_->setLastObservationTimestamp(stamp);
  ball_model_->setLastDetectedPosition(position);
}

void KalmanFilter::timeUpdateStep(double dt, bool zero_velocity_model)
{
  /// | Implement your code here |
  /// v                          v

  

  /// ^                          ^
  /// | -------- End ----------- |

  ball_model_->setTimestamp(ros::Time::now());
  ball_model_->setPosition(getPredictedPosition().x, getPredictedPosition().y, getPredictedPosition().z);
  ball_model_->setVelocity(getPredictedVelocity().x, getPredictedVelocity().y, getPredictedVelocity().z);
}

void KalmanFilter::correctionStep()
{
  /// | Implement your code here |
  /// v                          v
  


  /// ^                          ^
  /// | -------- End ----------- |

  ball_model_->setTimestamp(ros::Time::now());
  ball_model_->setPosition(getPredictedPosition().x, getPredictedPosition().y, getPredictedPosition().z);
  ball_model_->setVelocity(getPredictedVelocity().x, getPredictedVelocity().y, getPredictedVelocity().z);
}

void KalmanFilter::initKalman(int state_size, int measurement_size)
{
  int type = CV_32F;

  kf_ = cv::KalmanFilter(state_size, measurement_size, 0, type);
  state_ = cv::Mat(state_size, 1, type); // [x, y, z, v_x, v_y, v_z]
  measurement_ = cv::Mat(measurement_size, 1, type); // [z_x, z_y, z_z]

  /// | Implement your code here |
  /// v                          v

  

  /// ^                          ^
  /// | -------- End ----------- |

  // Initialize diagonal error covariance of time update with low confidence
  kf_.errorCovPre.at<float>(0)  = 0.02;
  kf_.errorCovPre.at<float>(7)  = 0.02;
  kf_.errorCovPre.at<float>(14) = 0.02;
  kf_.errorCovPre.at<float>(21) = 0.10;
  kf_.errorCovPre.at<float>(28) = 0.10;
  kf_.errorCovPre.at<float>(35) = 0.10;

  // Initialize diagonal error covariance of measurement update with low confidence
  kf_.errorCovPost.at<float>(0)  = 0.02;
  kf_.errorCovPost.at<float>(7)  = 0.02;
  kf_.errorCovPost.at<float>(14) = 0.02;
  kf_.errorCovPost.at<float>(21) = 0.10;
  kf_.errorCovPost.at<float>(28) = 0.10;
  kf_.errorCovPost.at<float>(35) = 0.10;
}
}
