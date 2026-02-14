#include <gtest/gtest.h>

#include <turtlebot3_ball_tracking_exercise/kalman_filter.h>

namespace turtlebot3 {

class KalmanFilterTestable : public KalmanFilter {
public:
  KalmanFilterTestable(BallModel::Ptr ball_model)
    : KalmanFilter(ball_model) {}

  // Make protected variables accessible
  cv::KalmanFilter& getKalmanFilter() {
    return kf_;
  }
  cv::Mat& getState() {
    return state_;
  }
};

class KalmanFilterTest : public ::testing::Test {
public:
  KalmanFilterTest() {
    ball_model_.reset(new BallModel());
    ball_model_->setUId(0);
    ball_model_->setMatched(true);
    ball_model_->setPosition(0, 0, 0);
    ball_model_->setDiameter(10);
    ball_model_->setLastObservationTimestamp(ros::Time(0));
    ball_model_->setLastDetectedPosition(cv::Point3d(0, 0, 0));

    kalman_filter_.reset(new KalmanFilterTestable(ball_model_));
  }
protected:
  BallModel::Ptr ball_model_;
  std::shared_ptr<KalmanFilterTestable> kalman_filter_;
};

TEST_F(KalmanFilterTest, timeUpdateStationary) {
  // Init
  cv::Point3d measurement(0, 0, 0);
  kalman_filter_->updateMeasurement(measurement, ros::Time(0));
  kalman_filter_->resetState();

  // time update
  kalman_filter_->timeUpdateStep(1.0);

  // compare with expected result
  cv::Point3f predicted_position = kalman_filter_->getPredictedPosition();
  EXPECT_FLOAT_EQ(predicted_position.x, 0.0f);
  EXPECT_FLOAT_EQ(predicted_position.y, 0.0f);
  EXPECT_FLOAT_EQ(predicted_position.z, 0.0f);
}

TEST_F(KalmanFilterTest, timeUpdateMovement) {
  // init post state
  cv::Mat& state = kalman_filter_->getState();
  state.at<float>(0) = 0.0f;
  state.at<float>(1) = 0.0f;
  state.at<float>(2) = 0.0f;
  state.at<float>(3) = 1.0f;
  state.at<float>(4) = 0.0f;
  state.at<float>(5) = 0.0f;
  kalman_filter_->getKalmanFilter().statePost = state;

  // time update
  kalman_filter_->timeUpdateStep(1.0);

  // compare with expected result
  cv::Point3f predicted_position = kalman_filter_->getPredictedPosition();
  EXPECT_FLOAT_EQ(predicted_position.x, 1.0f);
  EXPECT_FLOAT_EQ(predicted_position.y, 0.0f);
  EXPECT_FLOAT_EQ(predicted_position.z, 0.0f);
}


TEST_F(KalmanFilterTest, correctionStep) {
  // init pre state
  cv::Mat& state = kalman_filter_->getState();
  state.at<float>(0) = 1.0f;
  state.at<float>(1) = 0.0f;
  state.at<float>(2) = 0.0f;
  state.at<float>(3) = 0.0f;
  state.at<float>(4) = 0.0f;
  state.at<float>(5) = 0.0f;
  kalman_filter_->getKalmanFilter().statePre = state;

  // init pre cov
  kalman_filter_->getKalmanFilter().errorCovPre.at<float>(0)  = 0.02f;
  kalman_filter_->getKalmanFilter().errorCovPre.at<float>(7)  = 0.02f;
  kalman_filter_->getKalmanFilter().errorCovPre.at<float>(14) = 0.02f;
  kalman_filter_->getKalmanFilter().errorCovPre.at<float>(21) = 0.10f;
  kalman_filter_->getKalmanFilter().errorCovPre.at<float>(28) = 0.10f;
  kalman_filter_->getKalmanFilter().errorCovPre.at<float>(35) = 0.10f;

  // measurement update + correction
  kalman_filter_->updateMeasurement(cv::Point3d(1.5, 0.0, 0.0), ros::Time(1));
  kalman_filter_->correctionStep();

  // compare with expected result
  cv::Point3f predicted_position = kalman_filter_->getPredictedPosition();
  EXPECT_NEAR(predicted_position.x, 1.4762f, 0.001f);
  EXPECT_FLOAT_EQ(predicted_position.y, 0.0f);
  EXPECT_FLOAT_EQ(predicted_position.z, 0.0f);
}

}

// Run all the tests that were declared with TEST()
int main(int argc, char **argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  ros::init(argc, argv, "turtlebot3_ball_tracking_test");
  ros::NodeHandle nh;
  return RUN_ALL_TESTS();
}


