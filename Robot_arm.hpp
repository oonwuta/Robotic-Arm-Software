#ifndef __ROBOT_ARM_H__
#define __ROBOT_ARM_H__
/**
 * @file robot_arm.h
 * @author Min
 * @brief Robotic arm control implementation
 * @version 1.0
 * @date 2024-12-31
 *
 * @copyright Copyright (c) 2024 Hiwonder
 *
 */
#include "stdint.h"
#include "stdbool.h"
#include "Hiwonder.hpp"
#include "./src/robot_arm/Kinematics.hpp"
#include "Config.h"

#define SERVO_NUM               6

// version number
#define SOFTWARE_VERSION        1

#define DEFAULT_X						  0.0f
#define DEFAULT_Y						  0.0f
#define DEFAULT_Z						  0.0f
#define DEFAULT_CLAW_OPEN_ANGLE			 90.0f
#define DEFAULT_CLAW_ROTATION_ANGLE		 90.0f

#define MIN_OPEN_ANGLE					  0.0f
#define MAX_OPEN_ANGLE					 90.0f
#define MIN_ROTATION_ANGLE			 	-90.0f
#define MAX_ROTATION_ANGLE				 90.0f

#define MIN_PITCH						-90.0f
#define MAX_PITCH						 90.0f

/* The starting base address of data stored in flash */
#define LOGO_BASE_ADDRESS          		   0UL  /* The base address is used to store the logo */
#define SERVOS_OFFSET_BASE_ADDRESS				 4096UL	/* The base address where the steering gear deviation is saved */
#define ACTION_FRAME_SUM_BASE_ADDRESS 	 8192UL  //4096UL /*This base address is used to store how many actions each action group has */
#define ACTION_GROUP_BASE_ADDRESS 		 12288UL //8192UL /*This base address is used to store the downloaded action group file */

#define ACTION_FRAME_SIZE					21  /* An action frame occupies 32 bytes */ 
#define ACTION_GROUP_SIZE			 	  8192  /* 8 kb memory space is reserved for 1 action group */
#define ACTION_GROUP_MAX_NUM               255  /* By default, up to 255 action groups can be stored. */

/* Get the lower eight bits of a */
#define GET_LOW_BYTE(A) ((uint8_t)(A))
/* Obtain the upper eight digits of a */
#define GET_HIGH_BYTE(A) ((uint8_t)((A) >> 8))
/* Combine the upper and lower eight bits into sixteen bits */
#define MERGE_HL(A, B) ((((uint16_t)(A)) << 8) | (uint8_t)(B))

#define DEFAULT_X						 15.0f
#define DEFAULT_Y						  0.0f
#define DEFAULT_Z						  2.0f

typedef enum
{
	ACTION_FRAME_START = 0,
	ACTION_FRAME_RUNNING,
	ACTION_FRAME_IDLE
}ActionFrameStatusTypeDef;

typedef enum
{
	ACTION_GROUP_START = 0,
	ACTION_GROUP_RUNNING,
	ACTION_GROUP_END_PERIOD,
	ACTION_GROUP_IDLE
}ActionGroupStatusTypeDef;

typedef struct
{
	uint8_t 				 index;				/* Current action frame number */
	uint32_t 				 time;				/* The running time of the current action frame */
	uint8_t					 status;			/* Current running flag */
}ActionFrameHandleTypeDef;

typedef struct
{
	uint8_t 				 index;				/* The number of the current action group */
	uint8_t					 sum;				/* The total number of action frames in the current action group */
	uint8_t					 running_times;		/* The number of runs of the current action group */
	uint8_t					 status;			/* Current running flag */
	uint32_t				 time;				/* The running time of the current action group */

	ActionFrameHandleTypeDef frame;
	
}ActionGroupHandleTypeDef;

typedef struct
{
	uint8_t 				 cmd;
	ActionGroupHandleTypeDef action_group;
}RobotArmHandleTypeDef;

typedef struct{
    float pitch_samples[5];     // e.g. {-60, -45, -30, -15, 0}
    int   num_pitch;

    int elbow_branches[2];      // {-1, +1}
    int num_elbow;

    float xy_offsets[4][2];     // small (dx,dy) offsets
    int num_offsets;

    float roll_angle;           // fixed or small set
}GraspPolicy;

class LeArm_t{
    public:
        void init(void);
        void reset(uint32_t time = 800);
        /**
        * @brief Robotic arm coordinate control interface
        * 
        * @param target_x target x-axis coordinate
        * @param target_y target y-axis coordinate
        * @param target_z target z-axis coordinate
        * @param pitch target pitch angle
        * @param min_pitch minimum pitch angle
        * @param max_pitch maximum pitch angle
        * @param time running time
        * @return true There is a solution
        *false no solution
        */
        uint8_t coordinate_set(float target_x,float target_y,float target_z,float pitch,float min_pitch,float max_pitch,uint32_t time);

        /* Single joint control interface */
        /* angle range[0,90] */
        void claw_set(float open_angle, uint32_t open_angle_time);
        /* angle range [-90, 90] */
        void roll_set(float rotation_angle, uint32_t rotation_angle_time);
        /* ID range [1, 6] in order from top to bottom */
        void knot_run(uint8_t id, int target_duty, uint32_t time);
        /* ID range [1, 6] in order from top to bottom */
        void knot_stop(uint8_t id);
        /* Servo position reading (based on pwm servo) */
        uint16_t knot_read(uint8_t id);

        void execute_joint_trajectory(const JointState* path, int N, uint32_t ms_per_step);
// #if (SERVO_TYPE == TYPE_PWM_SERVO)
        /* Determine whether the servo movement is completed (bus servo cannot use this function) */
        bool knot_finish(uint8_t id);
// #else
        bool LeArm_t::candidateGenerator(float x, float y, float z, const GraspPolicy &policy, std::vector<JointState> &candidates);

        bool isCollision(const JointState q);

        void serial_servo_offset_init(void);
// #endif
        void execute_joint_state(const JointState &q, uint32_t time);
        
        bool solve_ik(float x, float y, float z, float pitch, float min_pitch, float max_pitch, JointState* out);
        /* Action group control interface */
        void action_group_reset(void);
        void action_group_stop(void);
        void action_group_erase(void);
        bool action_group_run(uint8_t action_group_index, uint8_t repeat_times);

        void action_run(uint8_t action_group_index, uint8_t repeat_times);

        /**
        * @brief action group data writing interface
        * 
        * @param self
        * @param action_group_index action group number
        * @param frame_num The total number of action frames in this action group
        * @param frame_index Which frame is the action frame being written? The value range is [0,255]
        * @param pdata frame data pointer
        * @param size frame data length
        */
        int action_group_save(uint8_t action_group_number, uint8_t frame_num,uint8_t frame_index,uint8_t* pdata,uint16_t size);

        /* Deviation setting interface */
        int8_t offset_read(uint8_t id);
        void offset_set(uint8_t id, int8_t value);
        void offset_save(void);


        uint8_t get_servo_type(void);
        
    private:
        Flash_ctl_t flash_obj;
// #if (SERVO_TYPE == TYPE_PWM_SERVO)
        PwmServo_t  pwmservo_obj;
// #else
        BusServo_t  busservo_obj;
        int8_t      bus_servo_offset[6];
// #endif
        KinematicsObjectTypeDef  kinematics;
        RobotArmHandleTypeDef robot_arm;

        uint8_t servo_type;
        uint8_t read_servo_type(void);
        uint8_t action_frame_run(uint8_t action_group_index, uint8_t frame_index);
        void theta2servo(KinematicsObjectTypeDef* self, float time);
        void action_group_init();
};

#endif
