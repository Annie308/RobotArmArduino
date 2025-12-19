#include <BasicLinearAlgebra.h>

using namespace BLA;
const float l1 = 5.0f; 
const float l2 = 10.0f;
const float l3 = 10.f;
const float l4 = 3.f;
const float l5 = 3.f;
const float l6 = 3.f;

#define PI 3.1415926535

Matrix<3> link1 = {0, l1, 0};
Matrix<3> link2 = {l2, 0, 0};
Matrix<3> link3 = {l3, 0, 0};

Matrix<3> link4 = { l4, 0,0};
Matrix<3> link5 = {0, l5, 0};
Matrix<3> link5_1 = {l5, 0, 0};
Matrix<3> link6 = {l6, 0, 0};

static bool isReachable(float t1, float t2, float t3) {
	return true;
}

//Inverse kinematics: cartesian to joint angles
Matrix<3> ik(float x, float y, float z) {
	Matrix<3> p_target= {x, y, z};

	p_target = p_target - link1 - link4 - link5_1 - link6;		

	//angle away from XY plane
	float t = atan2(p_target(2), p_target(0));

	//rotate on the y axis to project onto XY plane
	Matrix<3,3> proj_max=
  {cos(t), 0, sin(t),
		0, 1, 0,
		-sin(t), 0, cos(t)};

	//projected point 
	Matrix<3> p_proj = proj_max * p_target;
	
	//defining new coordinates 
	float x1 = p_proj(0), y1 = p_proj(1);
	float r1 = sqrt(x1*x1 + y1 * y1);			//new length
	float phi = atan2(y1, x1);					//angle from base to projected point
	
	//angle from the new point using cosine law
	float cos_t2 = (l2 * l2 + r1 * r1 - (l3) * (l3)) / (2.f * l2 * r1);
	cos_t2 = min(1.0f, max(-1.0f, cos_t2));						//constraints
	
	float cos_t3 = (l2 * l2 + (l3) * (l3) - r1 * r1) / (2.f * l2 * (l3));
	cos_t3 = min(1.0f, max(-1.0f, cos_t3));						//constraints

	//case 1: elbow up
	float t2 = phi + acos(cos_t2);
	float t3 = -PI + acos(cos_t3);
	float t1 = -t;

	//case 2: elbow down
	if (!isReachable(t1, t2, t3)) {
		t2 = phi - acos(cos_t2);
		t3 = PI - acos(cos_t3);
	};
  Matrix<3> result = {t1, t2, t3};
	return result;
}

Matrix<3> wristIk(float x, float y, float z, float roll, float pitch, float yaw) {

	//getting desired rotation matrices
	//roll about X
	Matrix<3,3> R_roll=
  {
    1, 0, 0,
		0, cos(roll), -sin(roll),
		0, sin(roll), cos(roll)
  };

	//Y
	Matrix<3,3> R_yaw=
  {
    cos(yaw), 0, sin(yaw),
		0, 1, 0,
		-sin(yaw), 0, cos(yaw)
  };

	//pitch about Z
	Matrix<3,3> R_pitch=
  {
	  cos(pitch), -sin(pitch), 0,
		sin(pitch), cos(pitch), 0,
		0, 0, 1
  };

	Matrix<3,3> goalRot=R_roll * R_pitch * R_yaw; // relative wrist rotation

	float t4, t5, t6;

	//constraints
	float sin_t5 = min(max(goalRot(0, 2), -1.0f), 1.0f);
	t5 = asinf(sin_t5);

	//check for gimbal lock
	bool gimbalLock = fabsf(fabs(sin_t5) - 1.0f) < 1e-5f;

	if (gimbalLock) {
		// Snap to 90
		t5 = (sin_t5 > 0 ? PI/2 : -PI/2);
		t4 = 0.0f;
		t6 = atan2f(goalRot(1, 0), goalRot(1, 1));
	}
	else {
		t4 = atan2f(-goalRot(1, 2), goalRot(2, 2));
		t6 = atan2f(-goalRot(0, 1), goalRot(0, 0));
	}
   Matrix<3> result = {t4, t5, t6};
	return result;
}

void setup(){

}

void loop(){

}




