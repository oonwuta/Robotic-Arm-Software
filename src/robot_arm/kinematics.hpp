#ifndef __KINEMATICS_H__
#define __KINEMATICS_H__

#include "stdbool.h"
#include "stdint.h"

/**
 * @file kinematics.hpp
 * @author Mobius
 * @brief Forward and inverse kinematics solution
 * @version 1.0
 * @date 2024-12-13
 *
 * @copyright Copyright (c) 2024 Hiwonder
 *
 */
 
 #define PI 3.1415926f
 
/* Connecting rod serial numbers are sorted from bottom to top. Unit：cm*/
#define LINKAGE_1    				 2.89f
#define LINKAGE_2					 10.43f
#define LINKAGE_3		 				8.9f
#define LINKAGE_4	 					17.7f

#define MIN_KNOT6_ANGLE							-90.0f
#define MAX_KNOT6_ANGLE							 90.0f
#define MIN_KNOT5_ANGLE							  0.0f
#define MAX_KNOT5_ANGLE							180.0f
#define MIN_KNOT4_ANGLE							-90.0f
#define MAX_KNOT4_ANGLE							 90.0f
#define MIN_KNOT3_ANGLE							-90.0f
#define MAX_KNOT3_ANGLE							 90.0f


typedef enum 
{
	K_OK = 1,
	INVAILD
}KinematicsStatusTypedef;

typedef struct
{
	float x;
	float y;
	float z;
}VectorObjectTypeDef;

typedef struct
{
	float rad;
	float theta;
}KnotObjectTypeDef;

typedef struct KinematicsObject KinematicsObjectTypeDef;
struct KinematicsObject
{
	float alpha;
	VectorObjectTypeDef vector;
	KnotObjectTypeDef knot[4];
};

/**
 * @brief radian system angle system
 * 
 * @param  rad
 * @return 角度 
 */
float rad2theta(float rad);

/**
 * @brief Convert angle system to radian system
 * 
 * @param theta
 * @return radians 
 */
float theta2rad(float theta);

/**
 * @brief 
 * 
 * @param self pointer to the object to be controlled
 * @return NULL 
 */
void kinematics_init(KinematicsObjectTypeDef* self);

/**
 * @brief Inverse kinematics solution
 * 
 * @param self pointer to the object to be controlled
 * @return K_OK There is a solution
 *INVAILD No solution
 */
uint8_t ikine(KinematicsObjectTypeDef* self, bool elbow = false);

/**
 * @brief Forward kinematics solution
 * 
 * @param knot0_theta The first joint angle from bottom to top
 * @param knot1_theta The second joint angle from bottom to top
 * @param knot2_theta The third joint angle from bottom to top
 * @param knot3_theta The fourth joint angle from bottom to top
 * @return VectorObjectTypeDef type structure
 */
VectorObjectTypeDef fkine(float knot0_theta, float knot1_theta, float knot2_theta, float knot3_theta);

#endif
