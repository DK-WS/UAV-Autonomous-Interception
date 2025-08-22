
#include "KalmanFilterS.h"

KalmanFilterS::KalmanFilterS() 
{}

KalmanFilterS::KalmanFilterS(int dynamParams, int measureParams, int controlParams, int type)
{
	init(dynamParams, measureParams, controlParams, type);
}

void KalmanFilterS::init(int DP, int MP, int CP, int type)
{
	CV_Assert(DP > 0 && MP > 0);
	CV_Assert(type == CV_32F || type == CV_64F);
	CP = std::max(CP, 0);

	statePre = cv::Mat::zeros(DP, 1, type);
	statePost = cv::Mat::zeros(DP, 1, type);
	transitionMatrix = cv::Mat::eye(DP, DP, type);

	processNoiseCov = cv::Mat::eye(DP, DP, type);
	measurementMatrix = cv::Mat::zeros(MP, DP, type);
	measurementNoiseCov = cv::Mat::eye(MP, MP, type);

	errorCovPre = cv::Mat::zeros(DP, DP, type);
	errorCovPost = cv::Mat::zeros(DP, DP, type);
	gain = cv::Mat::zeros(DP, MP, type);

	if (CP > 0)
		controlMatrix = cv::Mat::zeros(DP, CP, type);
	else
		controlMatrix.release();

	temp1.create(DP, DP, type);
	temp2.create(MP, DP, type);
	temp3.create(MP, MP, type);
	temp4.create(MP, DP, type);
	temp5.create(MP, 1, type);
}

const cv::Mat& KalmanFilterS::predict(const cv::Mat& control)
{
	// update the state: x'(k) = A*x(k)
	statePre = transitionMatrix * statePost;

	if (!control.empty())
		// x'(k) = x'(k) + B*u(k)
		statePre += controlMatrix * control;

	// update error covariance matrices: temp1 = A*P(k)
	temp1 = transitionMatrix * errorCovPost;

	// P'(k) = temp1*At + Q

	double alpha = 1.0;
	double beta = 1.0;
	// errorCovPre = alpha * temp1.t() * transitionMatrix + beta * processNoiseCov
	gemm(temp1, transitionMatrix, alpha, processNoiseCov, beta, errorCovPre, cv::GEMM_2_T);

	// handle the case when there will be measurement before the next predict.
	statePre.copyTo(statePost);
	errorCovPre.copyTo(errorCovPost);

	return statePre;
}

const cv::Mat& KalmanFilterS::correct(const cv::Mat& measurement)
{
	// temp2 = H*P'(k)
	temp2 = measurementMatrix * errorCovPre;

	double alpha = 1.0;
	double beta = 1.0;
	// temp3 = temp2*Ht + R

	// temp3 = alpha * temp2.t() * measurementMatrix + beta * measurementNoiseCov
	gemm(temp2, measurementMatrix, alpha, measurementNoiseCov, beta, temp3, cv::GEMM_2_T);

	// temp4 = inv(temp3)*temp2 = Kt(k)
	solve(temp3, temp2, temp4, cv::DECOMP_SVD);

	// K(k)
	gain = temp4.t();

	// temp5 = z(k) - H*x'(k)
	temp5 = measurement - measurementMatrix * statePre;

	// x(k) = x'(k) + K(k)*temp5
	statePost = statePre + gain * temp5;

	// P(k) = P'(k) - K(k)*temp2
	errorCovPost = errorCovPre - gain * temp2;

	return statePost;
}
