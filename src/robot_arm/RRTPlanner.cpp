#include "RRTPlanner.hpp"
#include <math.h>
#include <stdlib.h>

// ---------- Utilities ----------
static inline float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

static inline float rand01()
{
    return (float)rand() / (float)RAND_MAX;
}

static inline float distL2_4(const JointState& a, const JointState& b)
{
    float s = 0.0f;
    for (int i = 0; i < 4; i++)
    {
        float d = a.theta[i] - b.theta[i];
        s += d * d;
    }
    return sqrtf(s);
}

static inline JointState lerp4(const JointState& a, const JointState& b, float t)
{
    JointState q = a;
    for (int i = 0; i < 4; i++)
        q.theta[i] = a.theta[i] + t * (b.theta[i] - a.theta[i]);

    // Keep non-planned fields stable (or set later)
    q.roll = a.roll;
    q.claw = a.claw;
    q.pitchused = a.pitchused;
    return q;
}

static JointState steerToward(const JointState& from, const JointState& to, float step_deg)
{
    JointState out = from;
    float d = distL2_4(from, to);
    if (d <= step_deg || d < 1e-6f)
        return to;

    float t = step_deg / d;
    for (int i = 0; i < 4; i++)
        out.theta[i] = from.theta[i] + t * (to.theta[i] - from.theta[i]);

    // Keep fields stable
    out.roll = from.roll;
    out.claw = from.claw;
    out.pitchused = from.pitchused;
    return out;
}

static JointState sampleRandom(const RRTConfig& cfg, const JointState& start, const JointState& goal)
{
    // Goal bias
    if (rand01() < cfg.goal_bias)
        return goal;

    JointState q = start;
    for (int i = 0; i < 4; i++)
        q.theta[i] = cfg.min_theta[i] + rand01() * (cfg.max_theta[i] - cfg.min_theta[i]);

    // leave roll/claw/pitchused as start’s for now (not planned dimensions)
    q.roll = start.roll;
    q.claw = start.claw;
    q.pitchused = start.pitchused;
    return q;
}

static bool edgeCollisionFree(const RRTConfig& cfg, const JointState& a, const JointState& b)
{
    // Check endpoints too (cheap and helps)
    if (isCollision(a) || isCollision(b)) return false;

    // Interpolate along segment
    for (int i = 1; i <= cfg.segment_checks; i++)
    {
        float t = (float)i / (float)(cfg.segment_checks + 1);
        JointState q = lerp4(a, b, t);
        if (isCollision(q)) return false;
    }
    return true;
}

// ---------- RRT ----------
struct Node
{
    JointState q;
    int parent; // index in nodes, -1 for root
};

static int nearestIndex(const std::vector<Node>& nodes, const JointState& q)
{
    int best = 0;
    float bestd = distL2_4(nodes[0].q, q);
    for (int i = 1; i < (int)nodes.size(); i++)
    {
        float d = distL2_4(nodes[i].q, q);
        if (d < bestd)
        {
            bestd = d;
            best = i;
        }
    }
    return best;
}

static void buildPath(const std::vector<Node>& nodes, int goal_idx, std::vector<JointState>& out_path)
{
    out_path.clear();
    int idx = goal_idx;
    while (idx >= 0)
    {
        out_path.push_back(nodes[idx].q);
        idx = nodes[idx].parent;
    }
    // reverse
    for (int i = 0, j = (int)out_path.size() - 1; i < j; i++, j--)
    {
        JointState tmp = out_path[i];
        out_path[i] = out_path[j];
        out_path[j] = tmp;
    }
}

bool rrtPlan(
    const JointState& start,
    const JointState& goal,
    const RRTConfig& cfg,
    std::vector<JointState>& out_path)
{
    out_path.clear();

    if (isCollision(start) || isCollision(goal))
        return false;

    std::vector<Node> nodes;
    nodes.reserve(cfg.max_iters + 1);
    nodes.push_back(Node{ start, -1 });

    for (uint32_t iter = 0; iter < cfg.max_iters; iter++)
    {
        JointState qrand = sampleRandom(cfg, start, goal);
        int near_idx = nearestIndex(nodes, qrand);
        JointState qnew = steerToward(nodes[near_idx].q, qrand, cfg.step_deg);

        // Clamp into limits (important with steer)
        for (int k = 0; k < 4; k++)
            qnew.theta[k] = clampf(qnew.theta[k], cfg.min_theta[k], cfg.max_theta[k]);

        // Collision check along edge
        if (!edgeCollisionFree(cfg, nodes[near_idx].q, qnew))
            continue;

        nodes.push_back(Node{ qnew, near_idx });
        int new_idx = (int)nodes.size() - 1;

        // Goal test
        if (distL2_4(qnew, goal) <= cfg.goal_threshold_deg)
        {
            // Try to connect directly to goal
            if (edgeCollisionFree(cfg, qnew, goal))
            {
                nodes.push_back(Node{ goal, new_idx });
                buildPath(nodes, (int)nodes.size() - 1, out_path);
                return true;
            }
        }
    }

    return false;
}

// ---------- Path smoothing ----------
void shortcutSmooth(
    const RRTConfig& cfg,
    std::vector<JointState>& path,
    int attempts)
{
    if (path.size() < 3) return;

    for (int a = 0; a < attempts; a++)
    {
        int n = (int)path.size();
        int i = (int)(rand01() * (n - 1));
        int j = (int)(rand01() * (n - 1));
        if (i == j) continue;
        if (i > j) { int t = i; i = j; j = t; }
        if (j <= i + 1) continue;

        if (edgeCollisionFree(cfg, path[i], path[j]))
        {
            // Remove intermediate points (i+1 ... j-1)
            path.erase(path.begin() + i + 1, path.begin() + j);
        }
    }
}