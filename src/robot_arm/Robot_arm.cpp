#include "./../../Robot_arm.hpp"  // Include the robot arm class/types (servos, flash, kinematics, constants)
#include "MotionTypes.hpp"
#include <vector>
/* Used to save the total number of action frames in existing action groups. */
uint8_t af_sum[ACTION_GROUP_MAX_NUM];	// For each action group slot, store how many frames it contains (0 = empty)

static float map(float x, float in_min, float in_max, float out_min, float out_max)
{
    // Linear mapping: convert x from [in_min..in_max] into [out_min..out_max]
    // Same idea as Arduino's map(), but using float and true division.
    return out_min + (x - in_min) * ((out_max - out_min) / (in_max - in_min));
}

//objective: change this to accept a list of movements or a coordinate system to aim to or both depending on the code generated
//it may be better to see if I can recieve a coordinate and if so that will work perfectly with this
static bool set_pitch_range(KinematicsObjectTypeDef* self, VectorObjectTypeDef* vector, float alpha1, float alpha2, bool elbow)
{
	float inc; // Step direction (either +1 degree or -1 degree)

	// Copy target (x,y,z) into the kinematics object we’re trying to solve
	self->vector.x = vector->x;
	self->vector.y = vector->y;
	self->vector.z = vector->z;

	// Determine whether to sweep pitch upward (+1) or downward (-1)
	inc = (alpha1 > alpha2) ? -1.0f : 1.0f;
	
	// Sweep self->alpha from alpha1 to alpha2, one degree at a time,
	// and attempt IK at each pitch until a valid solution is found.
	for (self->alpha = alpha1;
		 (inc > 0) ? (self->alpha < alpha2) : (self->alpha >= alpha2);
		 self->alpha += inc)
	{
		// ikine(self) tries to solve inverse kinematics for the current alpha and vector
		// If successful, we found a valid joint configuration.
		if (ikine(self, elbow) == K_OK)
		{
			return true; // Found a working pitch in that range
		}
	}
	return false; // No IK solution found anywhere in the swept pitch range
}


void LeArm_t::theta2servo(KinematicsObjectTypeDef* self, float time)
{
	float target_angle[4] = {0}; // Servo target angles for joints 0..3

	// Convert solved joint angles (theta) into servo angles.
	// These offsets/inversions are specific to the mechanical linkage and servo orientation.
	target_angle[0] = 90.0f + self->knot[0].theta;        // Joint0 centered at 90
	target_angle[1] = 180.0f - self->knot[1].theta;       // Joint1 inverted
	target_angle[2] = 90.0f + self->knot[2].theta;        // Joint2 centered at 90
	target_angle[3] = 90.0f + self->knot[3].theta;        // Joint3 centered at 90

	// Send targets to either PWM servos OR bus servos depending on servo_type
	for (uint8_t i = 0; i < 4; i++)
	{
		// servo_type == 0 means PWM servo
		if(servo_type == 0){
			// Command PWM servo channel i to angle target_angle[i] over `time`
    		pwmservo_obj.set_angle(i, target_angle[i], time);
		}
		else{
			// Bus servo expects a "position" pulse/units rather than degrees.
			// Map 0..180 degrees into roughly 125..875 (device-specific range).
			target_angle[i] = map(target_angle[i], 0, 180, 125, 875);

			// Note: bus servo IDs here are 6-i (so joint0->6, joint1->5, etc.)
			busservo_obj.set_position(6-i, target_angle[i], time);
		}
	}
}

/* 
 * Comments show bus servo numbering meanings (mechanical conventions)
 * No. 6 steering gear left + right -
 * No. 5 steering gear front + rear -
 * No. 4 steering gear front-rear+
 * No. 3 steering gear front-rear+
 */
uint8_t LeArm_t::coordinate_set(float target_x,float target_y,float target_z,
                                float pitch,float min_pitch,float max_pitch,uint32_t time)
{
	bool result1_state, result2_state; // Whether each pitch sweep found a valid IK solution
	
	// We compute two candidate kinematics solutions:
	//  - one sweeping from pitch toward min_pitch
	//  - one sweeping from pitch toward max_pitch
	KinematicsObjectTypeDef kinematics_result1;
	KinematicsObjectTypeDef kinematics_result2;	
	VectorObjectTypeDef vector;

	// Build target position vector
	vector.x = target_x;
	vector.y = target_y;
	vector.z = target_z;
	
	// Try to find any valid alpha between pitch and min_pitch
	result1_state = set_pitch_range(&kinematics_result1, &vector, pitch, min_pitch, false);

	// Try to find any valid alpha between pitch and max_pitch
	result2_state = set_pitch_range(&kinematics_result2, &vector, pitch, max_pitch, false);
	
	if (result1_state)
	{
		// Start by choosing result1 as the selected solution
		kinematics.alpha = kinematics_result1.alpha;
		kinematics.vector.x = kinematics_result1.vector.x;
		kinematics.vector.y = kinematics_result1.vector.y;
		kinematics.vector.z = kinematics_result1.vector.z;

		// Copy all 4 joint thetas from result1
		for (uint8_t i = 0; i< 4; i++)
		{
			kinematics.knot[i].theta = kinematics_result1.knot[i].theta;
		}
		
		if (result2_state)
		{
			// If both solutions exist, pick the one whose alpha is closest to requested pitch
			if (fabs(kinematics_result2.alpha - pitch) < fabs(kinematics_result1.alpha - pitch))
			{
				// Choose result2 as better (closer pitch)
				kinematics.alpha = kinematics_result2.alpha;
				kinematics.vector.x = kinematics_result2.vector.x;
				kinematics.vector.y = kinematics_result2.vector.y;
				kinematics.vector.z = kinematics_result2.vector.z;

				// Copy thetas from result2
				for (uint8_t i = 0; i< 4; i++)
				{
					kinematics.knot[i].theta = kinematics_result2.knot[i].theta;
				}			
			}
		}
	}
	else
	{
		// result1 failed; if result2 exists, use it
		if (result2_state)
		{
			kinematics.alpha = kinematics_result2.alpha;
			kinematics.vector.x = kinematics_result2.vector.x;
			kinematics.vector.y = kinematics_result2.vector.y;
			kinematics.vector.z = kinematics_result2.vector.z;

			for (uint8_t i = 0; i< 4; i++)
			{
				kinematics.knot[i].theta = kinematics_result2.knot[i].theta;
			}
		}
		else
		{
			// Neither pitch sweep found a valid IK solution => cannot reach that coordinate
			return false;
		}
	}

	// Clear temporary states (not strictly needed; local vars will go out of scope)
	result1_state = 0;
	result2_state = 0;

	// Convert chosen kinematics thetas to servo commands and send to motors
	theta2servo(&kinematics, time);

	return true; // Command issued successfully
}

/*
 * No. 2 steering gear: turn right - turn left +
 */
void LeArm_t::roll_set(float rotation_angle, uint32_t rotation_angle_time)
{
	float target_rotation_angle;
	
	// Clamp rotation_angle into allowed range [MIN_ROTATION_ANGLE, MAX_ROTATION_ANGLE]
	rotation_angle = rotation_angle > MAX_ROTATION_ANGLE ? MAX_ROTATION_ANGLE : \
					(rotation_angle < MIN_ROTATION_ANGLE ? MIN_ROTATION_ANGLE : rotation_angle);
	
	// Convert roll command into servo angle convention
	target_rotation_angle = 90.0f - rotation_angle;

	if(servo_type == 0){
		// PWM servo: channel 4 is roll servo (based on your mapping)
		pwmservo_obj.set_angle(4, target_rotation_angle, rotation_angle_time);
	}
	else{
		// Bus servo: map 0..180 degrees to device-specific angle units 30..210
		target_rotation_angle = map(target_rotation_angle, 0, 180, 30, 210);

		// Bus servo with ID 2 is roll servo
		busservo_obj.set_angle(2, target_rotation_angle, rotation_angle_time);
	}
}

/*
 * No. 1 servo Open-Close+
 */
void LeArm_t::claw_set(float open_angle, uint32_t open_angle_time)
{
	float target_open_angle;
	
	// Clamp open angle into allowed range
	open_angle = open_angle > MAX_OPEN_ANGLE ? MAX_OPEN_ANGLE : \
				(open_angle < MIN_OPEN_ANGLE ? MIN_OPEN_ANGLE : open_angle);

	// Convert desired claw open amount into servo angle convention
	target_open_angle = 90.0f - open_angle;

	if(servo_type == 0){
		// PWM servo: channel 5 controls claw
		pwmservo_obj.set_angle(5, target_open_angle, open_angle_time);
	}
	else{
		// Bus servo: map 0..90 degrees to 200..700 units (device-specific)
		target_open_angle = map(target_open_angle, 0, 90, 200, 700);

		// Bus servo ID 1 controls claw position
		busservo_obj.set_position(1, target_open_angle, open_angle_time);
	}
}

void LeArm_t::knot_run(uint8_t id, int target_duty, uint32_t time)
{
	if(servo_type == 0){
		// Special clamp for id==1 (likely claw?) when PWM, to avoid over-driving
		if(id == 1 && target_duty > 1500)
		{
			target_duty = 1500;
		}

		// PWM indexing uses (6-id) mapping (servo IDs reversed vs internal indices)
		pwmservo_obj.set_duty(6-id, target_duty, time);
	}
	else{
		// Bus servo: clamp duty/position depending on servo id
		if(id == 1)
		{
			// Servo 1 has a smaller/unique safe range
			target_duty = target_duty > 700 ? 700 : (target_duty < 200? 200 : target_duty);
		}else{
			// Other servos use general range
			target_duty = target_duty > 875? 875 : (target_duty < 125? 125 : target_duty);
		}

		// Send bus servo position
		busservo_obj.set_position(id, target_duty, time);
	}
}

void LeArm_t::knot_stop(uint8_t id)
{
	if(servo_type == 0){
		// Stop PWM servo channel (again mapping ID->channel via 6-id)
		pwmservo_obj.stop(6-id);
	}
	else{
		// Stop bus servo device id
		busservo_obj.stop(id);
	}
}

uint16_t LeArm_t::knot_read(uint8_t id)
{
	if(servo_type == 0){
		// Read PWM duty for that servo channel
		uint16_t duty = pwmservo_obj.read_duty(6-id);
		return duty;
	}
	else{
		// Read bus servo last/actual position
		return busservo_obj.read_position(id);
	}
}

bool LeArm_t::knot_finish(uint8_t id)
{
	// NOTE: For bus servos this always returns true (so code assumes "done")
	// For PWM servos it checks whether servo motion is complete.
	if(servo_type == 0){
		return pwmservo_obj.is_ready(6-id);
	}
	else{
		return true;
	}
}

void LeArm_t::action_group_erase()
{
	// Clear the in-RAM table of action-group frame counts
    memset(af_sum, 0, sizeof(af_sum));

	// Erase flash sector holding the frame-count table
    flash_obj.erase_sector(ACTION_FRAME_SUM_BASE_ADDRESS);

	// Write the cleared table back into flash
    flash_obj.write(ACTION_FRAME_SUM_BASE_ADDRESS,(uint8_t*)af_sum,sizeof(af_sum));

    delay(5); // Give flash time to finish internal write
}

void LeArm_t::action_group_init()
{
	uint8_t read_logo[9] = {0};              // Buffer to read logo marker from flash
	const uint8_t logo[] = "Hiwonder";       // Expected marker string
	uint8_t offset_val[6] = {0,0,0,0,0,0};   // Default servo offsets (6 servos)

    // Read stored marker and action-frame counts from flash
    flash_obj.read(LOGO_BASE_ADDRESS, read_logo, sizeof(read_logo));
	flash_obj.read(ACTION_FRAME_SUM_BASE_ADDRESS, af_sum, sizeof(af_sum));

	// Verify marker matches; if not, treat flash as uninitialized and reset stored data
	for (uint8_t i = 0; i < sizeof(read_logo); i++)
	{
		if (read_logo[i] != logo[i])
		{
			// Initialize frame-count table (write current af_sum, then overwrite below via erase)
			flash_obj.write(ACTION_FRAME_SUM_BASE_ADDRESS,(uint8_t*)af_sum,sizeof(af_sum));

			// Store the marker in flash so next boot knows it's initialized
            flash_obj.erase_sector(LOGO_BASE_ADDRESS);
            flash_obj.write(LOGO_BASE_ADDRESS, (uint8_t*)logo, sizeof(logo));

			// Reset servo offsets stored in flash
			flash_obj.erase_sector(SERVOS_OFFSET_BASE_ADDRESS);	
			flash_obj.write(SERVOS_OFFSET_BASE_ADDRESS, offset_val, sizeof(offset_val));

			// Erase all action groups (frame counts + data)
			action_group_erase();
            return;
		}
	}

	// If PWM servos, load stored offsets from flash and apply them
	if(servo_type == 0){
		flash_obj.read(SERVOS_OFFSET_BASE_ADDRESS, offset_val, sizeof(offset_val));
		for(uint8_t i = 0; i < 6; i++)
		{
			offset_set(i+1, (int8_t)offset_val[i]);
		}
	}
}

/* Array contents of an action frame
 * frame[0] : number of servos controlled in this frame
 * frame[1] + frame[2] << 8 : duration time (little-endian)
 * For each controlled servo i:
 *   frame[3 + i*3] : servo id
 *   frame[4 + i*3] + frame[5 + i*3] << 8 : servo pulse width/position (little-endian)
 *
 * Return: 0 operation failed, 1 completed (but your code returns status enum)
 */
uint8_t frame[ACTION_FRAME_SIZE]; // Global buffer to read one frame from flash into RAM

uint8_t LeArm_t::action_frame_run(uint8_t action_group_index, uint8_t frame_index)
{
	uint8_t set_id;              // Servo ID from frame data
	uint8_t control_servos_sum;  // How many servos this frame controls
	
	uint16_t set_duty_num;       // Target duty/position for a servo
	uint32_t ag_addr_offset;     // Offset for action group in flash
	uint32_t af_addr_offset;     // Offset for frame in flash

	// State machine controlling one frame execution
	switch(robot_arm.action_group.frame.status)
	{
		case ACTION_FRAME_START:
			// Compute absolute flash address for this frame
			ag_addr_offset = action_group_index * ACTION_GROUP_SIZE;
			af_addr_offset = frame_index * ACTION_FRAME_SIZE;

			// Read frame bytes from flash into global buffer "frame"
			flash_obj.read(ACTION_GROUP_BASE_ADDRESS + ag_addr_offset + af_addr_offset,
						frame, sizeof(frame));

			// First byte tells number of servo commands
			control_servos_sum = frame[0];

			// Safety: if frame claims too many servos, abort by returning START (odd choice)
			if (control_servos_sum > SERVO_NUM)
			{
				return ACTION_FRAME_START;
			}

			// Extract time from little-endian bytes frame[1], frame[2]
			robot_arm.action_group.frame.time = MERGE_HL(frame[2], frame[1]);

			// Issue commands for each servo listed in this frame
			for (uint8_t i = 0; i < control_servos_sum; i++)
			{
				set_id = frame[3 + i * 3]; // Read servo id
				set_duty_num = (uint16_t)MERGE_HL(frame[5 + i * 3], frame[4 + i * 3]); // Read 16-bit duty
				knot_run(set_id, (int)set_duty_num, robot_arm.action_group.frame.time); // Command servo
			}

			delay(10); // Small delay after issuing servo commands

			// Transition to RUNNING state
			robot_arm.action_group.frame.status = ACTION_FRAME_RUNNING;
			break;
		
		case ACTION_FRAME_RUNNING:
			delay(100); // Polling interval / timing chunk

			if(servo_type == 0){
				// PWM servo case: check all PWM channels are ready (movement complete)
				// NOTE: This checks channels 0..5 (not using the id mapping here)
				if (pwmservo_obj.is_ready(0) && pwmservo_obj.is_ready(1) && pwmservo_obj.is_ready(2)
					&& pwmservo_obj.is_ready(3) && pwmservo_obj.is_ready(4) && pwmservo_obj.is_ready(5))
				{
					// Frame complete: advance frame index and go idle so caller can start next frame
					robot_arm.action_group.frame.index++;
					robot_arm.action_group.frame.status = ACTION_FRAME_IDLE;
				}
			}
			else{
				// Bus servo case: no "is_ready" so it uses elapsed time instead
				static uint32_t tick_time = 0; // WARNING: static persists across calls/groups; reset logic matters
				tick_time += 100;              // Accumulate time in 100ms increments

				// If we've waited at least the frame time, consider it complete
				if (tick_time >= robot_arm.action_group.frame.time)
				{
					tick_time = 0; // reset accumulator for next frame

					robot_arm.action_group.frame.index++;
					robot_arm.action_group.frame.status = ACTION_FRAME_IDLE;
				}
			}
			break;
		
		case ACTION_FRAME_IDLE:
			// Do nothing; caller will decide when to start next frame
			break;
		
		default:
			// Unknown state => do nothing
			break;
	}

	// Return the current frame status so caller can decide next action
	return robot_arm.action_group.frame.status;
}

bool LeArm_t::action_group_run(uint8_t action_group_index, uint8_t running_times)
{
	// This is a non-blocking-ish state machine, but action_run() below wraps it in a blocking loop.
	static bool state = true; // "true" means action group finished/idle
	switch (robot_arm.action_group.status)
	{
		case ACTION_GROUP_START:
			state = false; // group is now running
			robot_arm.action_group.running_times = running_times;  // how many loops to run the group
			robot_arm.action_group.index = action_group_index;     // which group
			robot_arm.action_group.frame.index = 0;                // start at frame 0

			// Read number of frames in this group from the frame-count table
			flash_obj.read(ACTION_FRAME_SUM_BASE_ADDRESS + action_group_index,
						&robot_arm.action_group.sum, 1);

			// If sum>0, the group exists; otherwise go idle immediately
			robot_arm.action_group.status = robot_arm.action_group.sum > 0 ?
											ACTION_GROUP_RUNNING : ACTION_GROUP_IDLE;
			break;

		case ACTION_GROUP_RUNNING:
			// Run current frame. If frame becomes IDLE, it finished and we should start the next frame.
			if(action_frame_run(robot_arm.action_group.index, robot_arm.action_group.frame.index) == ACTION_FRAME_IDLE)
			{
				// If we've executed all frames, move to end-period handling
				if (robot_arm.action_group.frame.index == robot_arm.action_group.sum)
				{
					robot_arm.action_group.status = ACTION_GROUP_END_PERIOD;
					robot_arm.action_group.frame.index = 0; // reset for potential repeats
				}
				else
				{
					// Start the next frame
					robot_arm.action_group.frame.status = ACTION_FRAME_START;
				}
			}
			break;

		case ACTION_GROUP_END_PERIOD:
			// Handle repeating the full action group
			if(robot_arm.action_group.running_times <= 1)
			{
				// Done repeating; go idle
				robot_arm.action_group.status = ACTION_GROUP_IDLE;
			}
			else
			{
				// Decrement repeat count and run again
				--robot_arm.action_group.running_times;
				robot_arm.action_group.status = ACTION_GROUP_RUNNING;
			}
			break;

		case ACTION_GROUP_IDLE:
			// Finished
			state = true;
			break;
		
		default:
			break;
	}

	return state; // true when done/idle, false while still running
}

void LeArm_t::action_run(uint8_t action_group_index, uint8_t repeat_times)
{
	// BLOCKING call: repeatedly call the state machine until it returns true (done)
	while(!action_group_run(action_group_index , repeat_times));

	// Reset status to allow next run from start
	action_group_reset();
}

void LeArm_t::action_group_reset()
{
	// Put group state back to START so the next call begins fresh
	robot_arm.action_group.status = ACTION_GROUP_START;
}

void LeArm_t::action_group_stop()
{
	// Stop all servos immediately
	for (uint8_t i = 0; i < SERVO_NUM; i++)
	{
		knot_stop(i); // NOTE: if knot_stop expects IDs 1..6, passing 0 may be a bug depending on SERVO_NUM definition
	}

	// Force group state to idle and reset frame state
	robot_arm.action_group.status = ACTION_GROUP_IDLE;
	robot_arm.action_group.frame.status = ACTION_FRAME_START;
}

int LeArm_t::action_group_save(uint8_t action_group_index, uint8_t frame_num,
                              uint8_t frame_index,uint8_t* pdata,uint16_t size)
{
	uint32_t ag_addr_offset;
	uint32_t af_addr_offset;
	uint32_t page_offset;
	uint32_t write_addr;
	uint16_t remaining_space;
	
	// Store indices for reference
	robot_arm.action_group.index = action_group_index;
	robot_arm.action_group.frame.index = frame_index;

	// Compute offsets into flash
	ag_addr_offset = action_group_index * ACTION_GROUP_SIZE;
	af_addr_offset = frame_index * ACTION_FRAME_SIZE;

	// page_offset is how far into a 256-byte flash page the write starts
	page_offset = af_addr_offset % 256;

	// absolute write address for this frame
	write_addr = ACTION_GROUP_BASE_ADDRESS + ag_addr_offset + af_addr_offset;

	// bytes left until end of the current page
	remaining_space = 256 - page_offset;
	
	/* If writing first frame of the group, erase the group's sector(s) first */
	if (frame_index == 0)
	{
		// Action group uses 8KB, sector erase is 4KB, so erase two sectors
		for (uint8_t i = 0; i < 2; i++)
		{
			flash_obj.erase_sector(ACTION_GROUP_BASE_ADDRESS + ag_addr_offset + (i * 4096));
		}
	}

	/* Cross-page write processing */
	// Many flash chips cannot write across page boundaries in one write command.
	// So if the frame doesn't fit in the remaining bytes of this page, split into two writes.
    if (remaining_space < ACTION_FRAME_SIZE) {
        flash_obj.write(write_addr, pdata, remaining_space);
        flash_obj.write(write_addr + remaining_space, pdata + remaining_space, ACTION_FRAME_SIZE - remaining_space);
    }else{
        flash_obj.write(write_addr, pdata, ACTION_FRAME_SIZE);
    }

	// If this was the last frame, update the frame-count table (af_sum) in flash
	if ((robot_arm.action_group.frame.index + 1) == frame_num)
	{
		flash_obj.read(ACTION_FRAME_SUM_BASE_ADDRESS,af_sum, sizeof(af_sum));
		af_sum[robot_arm.action_group.index] = frame_num;

		// NOTE: Erasing ACTION_FRAME_SUM_BASE_ADDRESS wipes the whole sector,
		// so you must rewrite the whole af_sum array (which you do).
		flash_obj.erase_sector(ACTION_FRAME_SUM_BASE_ADDRESS);
		flash_obj.write(ACTION_FRAME_SUM_BASE_ADDRESS,(uint8_t*)af_sum,sizeof(af_sum));

		delay(5);
		return 1; // done saving full group
	}
	return 0; // still receiving frames
}

// 0: PWM servo, 1: Bus servo
uint8_t LeArm_t::read_servo_type(void)
{
	// Try multiple times to detect bus servo presence
	for(int i = 0 ; i < 6 ; i++){
		// If bus servo returns something other than -2048, treat that as "bus servo exists"
		// NOTE: This always reads angle of servo ID 1, not i+1. That's intentional detection, but odd.
		if(busservo_obj.read_angle(1) != -2048){
			Serial.println("serial servo");
			return 1;
		}
		delay(50);
	}

	// If detection fails, assume PWM servos
	Serial.println("pwm servo");
	return 0;
}

void LeArm_t::init(void)
{
    flash_obj.init(); // Initialize flash driver

	// Initialize Serial1 for bus servos (UART)
	Serial1.begin(115200 ,SERIAL_8N1 , BUS_RX , BUS_TX);

    busservo_obj.init(&Serial1); // Attach UART to bus servo driver

	servo_type = read_servo_type(); // Detect whether PWM or bus servos are connected

	if(servo_type == 0){
		// Initialize PWM servo driver
    	pwmservo_obj.init();
	}else{
		// For bus servos: load offsets and reset the arm to a known pose
		serial_servo_offset_init();
		reset(1000);
	}

	// Initialize kinematics structure (link lengths, joint limits, etc.)
	kinematics_init(&kinematics);

	// Clear robot_arm handle struct to all zeros (reset state machines, counters)
	memset(&robot_arm, 0, sizeof(RobotArmHandleTypeDef));

	// Load action-group metadata / offsets from flash
	action_group_init();
}

void LeArm_t::reset(uint32_t time)
{
	// Move all servos to a defined "home" pose.
	// For PWM: uses predefined duty constants.
	// For bus: uses fixed numeric positions.
	execute_joint_state(JOINTHOME, time);
	/*if(servo_type == 0){
		knot_run(6, SERVO6_RESET_DUTY, time);
		knot_run(5, SERVO5_RESET_DUTY, time);
		knot_run(4, SERVO4_RESET_DUTY, time);
		knot_run(3, SERVO3_RESET_DUTY, time);
		knot_run(2, SERVO2_RESET_DUTY, time);
		knot_run(1, SERVO1_RESET_DUTY, time);
	}else{
		knot_run(6, 500, time);
		knot_run(5, 408, time);
		knot_run(4, 129, time);
		knot_run(3, 177, time);
		knot_run(2, 500, time);
		knot_run(1, 226, time);
	}*/
}

void LeArm_t::execute_joint_state(const JointState &q, uint32_t time)
{

	float servo_angle[4];

    // Convert joint angles (theta) -> servo angles (degrees), same as theta2servo()
    servo_angle[0] = 90.0f + q.theta[0];
    servo_angle[1] = 180.0f - q.theta[1];
    servo_angle[2] = 90.0f + q.theta[2];
    servo_angle[3] = 90.0f + q.theta[3];

	// Send targets to either PWM servos OR bus servos depending on servo_type
	for (uint8_t i = 0; i < 4; i++)
	{
		// servo_type == 0 means PWM servo
		if(servo_type == 0){
			// Command PWM servo channel i to angle target_angle[i] over `time`
    		pwmservo_obj.set_angle(i, servo_angle[i], time);
		}
		else{
			// Bus servo expects a "position" pulse/units rather than degrees.
			// Map 0..180 degrees into roughly 125..875 (device-specific range).
			servo_angle[i] = map(servo_angle[i], 0, 180, 125, 875);

			// Note: bus servo IDs here are 6-i (so joint0->6, joint1->5, etc.)
			busservo_obj.set_position(6-i, servo_angle[i], time);
		}
	}
}



bool LeArm_t::solve_ik(float x, float y, float z, float pitch, float min_pitch, float max_pitch, bool elbow, JointState* out)	
{
	if (!out) return false;

    KinematicsObjectTypeDef r1 = {0}, r2 = {0};
    VectorObjectTypeDef v;
    v.x = x;
    v.y = y;
    v.z = z;

    bool ok1 = set_pitch_range(&r1, &v, pitch, min_pitch, elbow);
    bool ok2 = set_pitch_range(&r2, &v, pitch, max_pitch, elbow);

    if (!ok1 && !ok2) return false;

    // Choose best result (closest alpha to requested pitch)
    KinematicsObjectTypeDef* best = nullptr;
    if (ok1 && ok2) {
        best = (fabsf(r2.alpha - pitch) < fabsf(r1.alpha - pitch)) ? &r2 : &r1;
    } else {
        best = ok1 ? &r1 : &r2;
    }

    for (uint8_t i = 0; i < 4; i++) {
        out->theta[i] = best->knot[i].theta;
    }
	out->pitchused = best->alpha;
	return true; // Command issued successfully
}

bool LeArm_t::candidateGenerator(float x, float y, float z, const GraspPolicy &policy, std::vector<JointState> &candidates)
{
	candidates.clear();
    candidates.reserve(10);
	for(int i = 0; i < policy.num_pitch; i++)
	{
		for(int j = 0; j < policy.num_elbow; j++)
		{
			for(int k = 0; k < policy.num_offsets; k++)
			{
				JointState temp;
				if (solve_ik(x + policy.xy_offsets[k][0], y + policy.xy_offsets[k][1], z, policy.pitch_samples[i], policy.pitch_samples[i] - 15, policy.pitch_samples[i] + 15, policy.elbow_branches[j], &temp))
				{
					candidates.push_back(q);

					if(candidates.size() >= 10)
						return true;
				}
			}
		}
	}
	return !candidates.empty();
}

bool isCollision(const JointState *q)
{
	if (q.theta[0] > MAX_KNOT3_ANGLE || q.theta[0] < MIN_KNOT3_ANGLE) return true;
    if (q.theta[1] > MAX_KNOT4_ANGLE || q.theta[1] < MIN_KNOT4_ANGLE) return true;
    if (q.theta[2] > MAX_KNOT5_ANGLE || q.theta[2] < MIN_KNOT5_ANGLE) return true;
    if (q.theta[3] > MAX_KNOT6_ANGLE || q.theta[3] < MIN_KNOT6_ANGLE) return true;

    // Gripper / pitch constraints
    if (q.claw > MAX_OPEN_ANGLE || q.claw < MIN_OPEN_ANGLE) return true;

	VectorObjectTypeDef ee = fkine(q.theta[0], q.theta[1], q.theta[2], q.theta[3]);

    const float Z_TABLE  = 0.0f;   //tune
    const float Z_MARGIN = 1.50f;
    const float Z_MAX    = 30.0f;  // tune
    const float R_MAX    = 25.0f;  // tune
    const float R_MIN    = 4.0f;   // optional keep-out near base

    float r = sqrtf(ee.x*ee.x + ee.y*ee.y);

    if (ee.z < Z_TABLE + Z_MARGIN) return true;
    if (ee.z > Z_MAX) return true;
    if (r > R_MAX) return true;
    if (r < R_MIN) return true;

	return false;
}

void execute_joint_trajectory(const JointState* path, int N, uint32_t ms_per_step)
{
	float target_angle[4] = {0}; // Servo target angles for joints 0..3

	// Convert solved joint angles (theta) into servo angles.
	// These offsets/inversions are specific to the mechanical linkage and servo orientation.
	

	for(int i = 0; i < N; i++)
	{
		       // Joint3 centered at 90
		target_angle[0] = 90.0f + path[i].theta[0];        // Joint0 centered at 90
		target_angle[1] = 180.0f - path[i].theta[1];       // Joint1 inverted
		target_angle[2] = 90.0f + path[i].theta[2];        // Joint2 centered at 90
		target_angle[3] = 90.0f + path[i].theta[3];
		// Send targets to either PWM servos OR bus servos depending on servo_type
		for (uint8_t j = 0; j < 4; j++)
		{
			// servo_type == 0 means PWM servo
			if(servo_type == 0){
			// Command PWM servo channel i to angle target_angle[i] over `time`
    		pwmservo_obj.set_angle(j, target_angle[j], ms_per_step);
			}
			else{
				// Bus servo expects a "position" pulse/units rather than degrees.
				// Map 0..180 degrees into roughly 125..875 (device-specific range).
				target_angle[j] = map(target_angle[j], 0, 180, 125, 875);

				// Note: bus servo IDs here are 6-i (so joint0->6, joint1->5, etc.)
				busservo_obj.set_position(6-j, target_angle[j], ms_per_step);
			}
		}
		delay(ms_per_step);
	}
}


int8_t LeArm_t::offset_read(uint8_t id)
{
	// Validate servo id is 1..6
	if(id > 6 || id < 1)
	{
		return 0;
	}

	if(servo_type == 0){
		// PWM servo driver stores offsets per channel
		return (int8_t)pwmservo_obj.read_offset(6 - id);
	}
	else{
		// Bus servo offsets tracked in RAM array
		return (int8_t)bus_servo_offset[id-1];
	}
}

void LeArm_t::offset_set(uint8_t id, int8_t value)
{
	// Validate servo id range
	if(id > 6 || id < 1)
	{
		return;
	}

	if(servo_type == 0){
		// PWM: set software offset for that channel
		pwmservo_obj.set_offset(6-id, (int)value);
	}
	else{
		// Bus: write offset to device (SetDev) and store locally
		busservo_obj.SetDev(id, (int)value);
		bus_servo_offset[id-1] = (int8_t)value;
	}
}

void LeArm_t::offset_save(void)
{
	if(servo_type == 0){
		uint8_t data[6];

		// Build byte array of current offsets
		for(uint8_t i = 0; i < 6; i++)
		{
			data[i] = (uint8_t)offset_read(i+1);
		}

		// Erase the sector then write offsets
		flash_obj.erase_sector(SERVOS_OFFSET_BASE_ADDRESS);

		// BUG/RISK: This loop writes the SAME data to the SAME address 6 times.
		// Probably intended to be a single write, not inside a loop.
		for(uint8_t i = 0; i < 6; i++)
		{
			flash_obj.write(SERVOS_OFFSET_BASE_ADDRESS, (uint8_t*)data, sizeof(data));
		}
	}else{
		// Bus servo: ask each servo to persist its offset internally
		for(int i = 0 ; i < 6 ; i++){
			busservo_obj.SaveDev(i+1);
		}
	}
}

uint8_t LeArm_t::get_servo_type(void)
{
  return servo_type; // Return cached servo type (0 PWM, 1 bus)
}

void LeArm_t::serial_servo_offset_init(void)
{
	// Only meaningful for bus servos
	if(servo_type == 1){
		// Read offset from each bus servo device and store in RAM
		for(int i = 0; i < 6; i++){
			bus_servo_offset[i] = busservo_obj.ReadDev(i+1);
		}
	}
}