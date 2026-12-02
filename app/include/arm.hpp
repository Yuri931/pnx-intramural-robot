#pragma once

#include <algorithm>
#include <cmath>

namespace arm
{

struct pose
{
    float q1;     // 大臂绝对角 rad
    float theta2; // 小臂绝对角 rad = phi + c
};

inline float wrap_pi(float a) noexcept
{
    while (a > 3.14159265f)
    {
        a -= 6.28318531f;
    }
    while (a < -3.14159265f)
    {
        a += 6.28318531f;
    }
    return a;
}

// l1 = O->E，l3 = E->P；c 已包含短臂夹角与零位。
// 返回 false 表示不可达或用肘上/肘下分支都解不出合法角。
inline bool inverse(float x, float y, float l1, float l3, float c, bool elbow_up,
    pose& out) noexcept
{
    const float r = std::sqrt(x * x + y * y);
    if (r > l1 + l3 || r < std::fabs(l1 - l3) || r < 1.0e-3f)
    {
        return false;
    }

    float cg = (r * r + l1 * l1 - l3 * l3) / (2.0f * r * l1);
    cg = std::clamp(cg, -1.0f, 1.0f);
    const float gamma = std::acos(cg);

    const float q1 = std::atan2(y, x) + (elbow_up ? gamma : -gamma);
    const float ax = l1 * std::cos(q1);
    const float ay = l1 * std::sin(q1);
    const float phi = std::atan2(y - ay, x - ax);

    out.q1 = wrap_pi(q1);
    out.theta2 = wrap_pi(phi + c);
    return true;
}
} // namespace arm