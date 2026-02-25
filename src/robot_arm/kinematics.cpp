#include "kinematics.hpp"
#include "math.h"
#include "string.h"

float theta2rad(float theta)
{
	return theta * PI / 180.0f;
}

float rad2theta(float rad)
{
	return rad * 180.0f / PI;
}

void kinematics_init(KinematicsObjectTypeDef* self)
{
	memset(self, 0, sizeof(KinematicsObjectTypeDef));
}

//knot 1 is the 360 degree motor on the bottom. knot two is the motor on top of the base. knot three is the subsequent motor, knot 4 is the same
//linkage2 is the longest bar, linkage 3 is the second longest bar, and linkage 4 is the last point to the mechanical grabber's longest point
//need to account for physical deadzones
//function is literally just to establish cartesian vector from current angles
VectorObjectTypeDef fkine(float knot1_theta, float knot2_theta, float knot3_theta, float knot4_theta)
{
	float length, height;
	VectorObjectTypeDef vector;
	//math for length and height makes sense and is correct but the linkage 1 logic is kind of strange. Need to see if grabbing logic accounts for it
	length = LINKAGE_2 * cos(theta2rad(knot2_theta)) + \
					 LINKAGE_3 * cos(theta2rad(knot2_theta) + theta2rad(knot3_theta)) + \
					 LINKAGE_4 * cos(theta2rad(knot3_theta) + theta2rad(knot3_theta) + theta2rad(knot4_theta));
	
	height = LINKAGE_2 * sin(theta2rad(knot2_theta)) + \
					 LINKAGE_3 * sin(theta2rad(knot2_theta) + theta2rad(knot3_theta)) + \
					 LINKAGE_4 * sin(theta2rad(knot3_theta) + theta2rad(knot3_theta) + theta2rad(knot4_theta)) + LINKAGE_1;

	vector.x = length * sin(theta2rad(knot1_theta));
	vector.y = length * cos(theta2rad(knot1_theta));
	vector.z = height;
	
	return vector;
}

/*
 * Joint limits (in degrees) expected by this IK solver:
 * -90 <= knot[0].theta <= 90    (base yaw / rotation)
 *   0 <= knot[1].theta <= 180   (shoulder)
 * -90 <= knot[2].theta <= 90    (elbow)
 * -90 <= knot[3].theta <= 90    (wrist / end-effector pitch compensation)
 */

//may need a youtube video on how to do this because i dont get how these variables are used off rip ;(
uint8_t ikine(KinematicsObjectTypeDef* self, bool elbow)
{
	// a,b,c,d are intermediate triangle values used for planar 2-link IK
	// length is XY-plane distance from origin to target
	// cos_knot2/sin_knot2 compute elbow angle via law of cosines
	float a, b, c, d, length, cos_knot2, sin_knot2;

	KnotObjectTypeDef knots[4]; // Local candidate solution for 4 joints (0..3)

	// Project target (x,y,z) into the XY plane distance: length = sqrt(x^2 + y^2)
	// This is the "horizontal reach" before accounting for wrist/link4 angle.
	length = sqrt(self->vector.x * self->vector.x + self->vector.y * self->vector.y);

	// Compute the wrist-adjusted planar target in the horizontal direction.
	// LINKAGE_4 is the final link (wrist/end-effector link) length.
	// alpha is the desired end-effector pitch angle (degrees).
	// We subtract the horizontal component of link4 from the total reach to find where the elbow/shoulder should aim.
	a = length - (LINKAGE_4 * cos(theta2rad(self->alpha)));

	// Compute the wrist-adjusted vertical target.
	// vector.z is the target height.
	// LINKAGE_1 is a base height offset (shoulder height above ground/base).
	// Subtract LINKAGE_1 and subtract the vertical component of link4.
	b = self->vector.z - LINKAGE_1 - (LINKAGE_4 * sin(theta2rad(self->alpha)));

	// Joint 0 (base rotation): angle in XY plane toward (x,y)
	// atan2 gives radians; convert to degrees for consistency with the rest of the system.
	knots[0].rad = atan2(self->vector.y, self->vector.x);
	knots[0].theta = rad2theta(knots[0].rad);

	// Solve for joint 2 (elbow) using law of cosines on triangle formed by link2 and link3 reaching (a,b).
	// cos(theta2) = (a^2 + b^2 - L2^2 - L3^2) / (2*L2*L3)
	cos_knot2 = ((a * a) + (b * b) - (LINKAGE_2 * LINKAGE_2) - (LINKAGE_3 * LINKAGE_3)) / (2 * LINKAGE_2 * LINKAGE_3);

	// If cos value is > 1, the target is unreachable (numerical/geometry).
	// NOTE: You might also want to check cos_knot2 < -1.0f for completeness.
	if(cos_knot2 > 1.0f || cos_knot2 < -1.0f)
	{
		return INVAILD; // No valid IK solution
	}

	// Choose the elbow "down" configuration by taking negative sqrt for sin.
	// sin = -sqrt(1 - cos^2) gives the negative branch.
	// (Other branch would be +sqrt => elbow-up solution.)
	sin_knot2 = -sqrt(1 - (cos_knot2 * cos_knot2));
	sin_knot2 = elbow? sin_knot2 * -1 : sin_knot2;
	// Elbow joint angle in radians from atan2(sin, cos)
	knots[2].rad = atan2(sin_knot2, cos_knot2);
	knots[2].theta = rad2theta(knots[2].rad);

	// Compute helper values for shoulder angle calculation.
	// This effectively forms a rotated triangle representation:
	// c = L2 + L3*cos(elbow)
	// d = L3*sin(elbow)
	c = LINKAGE_2 + LINKAGE_3 * cos(knots[2].rad);
	d = LINKAGE_3 * sin(knots[2].rad);

	// Solve shoulder joint (joint 1).
	// Common 2-link IK form:
	// theta1 = atan2(b, a) - atan2(d, c)
	//
	// Your code uses: atan2(c, d) - atan2(a, b)
	// which is an equivalent form only if your coordinate conventions are swapped.
	// (This depends on how you define a/b axes and the servo zero directions.)
	knots[1].rad = atan2(c, d) - atan2(a, b);
	knots[1].theta = rad2theta(knots[1].rad);

	// Joint 3 (wrist pitch): enforce end-effector pitch = alpha
	// alpha = shoulder + elbow + wrist  => wrist = alpha - shoulder - elbow
	knots[3].theta = self->alpha - knots[1].theta - knots[2].theta;
	knots[3].rad = theta2rad(knots[3].theta);

	// Check joint limits for all joints.
	// MIN_KNOT6_ANGLE..MAX_KNOT6_ANGLE correspond to joint 0 (base), despite name "knot6"
	// MIN_KNOT5_ANGLE..MAX_KNOT5_ANGLE correspond to joint 1
	// MIN_KNOT4_ANGLE..MAX_KNOT4_ANGLE correspond to joint 2
	// MIN_KNOT3_ANGLE..MAX_KNOT3_ANGLE correspond to joint 3
	if ((knots[0].theta > MIN_KNOT6_ANGLE) && (knots[0].theta < MAX_KNOT6_ANGLE) &&	\
		(knots[1].theta > MIN_KNOT5_ANGLE) && (knots[1].theta < MAX_KNOT5_ANGLE) &&	\
		(knots[2].theta > MIN_KNOT4_ANGLE) && (knots[2].theta < MAX_KNOT4_ANGLE) &&	\
		(knots[3].theta > MIN_KNOT3_ANGLE) && (knots[3].theta < MAX_KNOT3_ANGLE))
	{
		// If all joints are within limits, copy the solution into the caller's kinematics object.
		for(uint8_t i = 0; i < 4; i++)
		{
			self->knot[i].rad = knots[i].rad;     // Save radians version
			self->knot[i].theta = knots[i].theta; // Save degrees version
		}
		return K_OK; // Success
	}
	else
	{
		// Solved geometry-wise, but violates joint limits
		return INVAILD;
	}
}
