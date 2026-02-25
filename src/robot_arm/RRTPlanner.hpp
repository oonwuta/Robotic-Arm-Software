#pragma once
#include <vector>
#include <stdint.h>

struct JointState
{
    float theta[4];
    float roll;
    float claw;
    float pitchused;
};

struct RRTConfig
{
    // Sampling & growth
    float step_deg = 6.0f;          // step size in joint space (deg)
    float goal_threshold_deg = 8.0f; // how close counts as “reached goal”
    float goal_bias = 0.20f;         // probability of sampling the goal [0..1]
    uint32_t max_iters = 3000;

    // Joint limits (deg) for theta[0..3]
    float min_theta[4];
    float max_theta[4];

    // Segment collision check resolution
    int segment_checks = 10;         // # of interpolation checks per edge
};

// You provide these:
bool isCollision(const JointState& q);

// Core API
bool rrtPlan(
    const JointState& start,
    const JointState& goal,
    const RRTConfig& cfg,
    std::vector<JointState>& out_path);

// Optional: smoothing
void shortcutSmooth(
    const RRTConfig& cfg,
    std::vector<JointState>& path,
    int attempts = 60);