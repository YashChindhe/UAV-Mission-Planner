#include <cassert>
#include <iostream>
#include "uav/pathfinder.hpp"
#include "uav/safety_verifier.hpp"
#include "uav/schemas.hpp"
#include "uav/state_machine.hpp"

int main() {
    // 1. Nominal transit
    uav::WorldState w;
    w.position_ned = {0.0, 0.0, -5.0};
    w.battery_pct = 90.0;
    w.heartbeat_age_ms = 30;
    w.current_mode = uav::MissionMode::TRANSIT;

    uav::AgentProposal p{uav::MissionMode::TRANSIT, {10.0, 0.0, -5.0}, 0.0, "nominal"};
    auto d = uav::verify_safety(w, p);
    assert(d.approved && d.enforced_mode == uav::MissionMode::TRANSIT);

    // 2. Bingo-Fuel RTB
    w.position_ned = {20.0, 0.0, -5.0};
    w.battery_pct = 20.0;  // < 15 + 20*0.35 = 22%
    d = uav::verify_safety(w, p);
    assert(!d.approved && d.enforced_mode == uav::MissionMode::RETURN_TO_LAUNCH);

    // 3. 3D Geofence
    w.battery_pct = 90.0;
    p.target_ned = {150.0, 0.0, -5.0};
    d = uav::verify_safety(w, p);
    assert(!d.approved && d.enforced_mode == uav::MissionMode::AVOID_OR_HOLD);

    // 4. NFZ A* detour
    std::vector<uav::Polygon2D> nfzs{{{4.0, 4.0}, {8.0, 4.0}, {8.0, 8.0}, {4.0, 8.0}}};
    auto path = uav::plan_detour_ned({0.0, 0.0, -5.0}, {12.0, 12.0, -5.0}, nfzs);
    assert(path.size() > 1);
    for (const auto& pt : path) {
        assert(!uav::point_in_polygon({pt[0], pt[1]}, nfzs[0]));
    }

    // 5. State machine legality
    uav::MissionStateMachine sm(uav::MissionMode::TAKEOFF);
    assert(sm.transition(uav::MissionMode::TRANSIT));
    assert(sm.transition(uav::MissionMode::RETURN_TO_LAUNCH));
    assert(!sm.transition(uav::MissionMode::TRANSIT));
    assert(sm.transition(uav::MissionMode::LAND));

    // 6. Segment-NFZ veto & EKF/spoof veto
    w.position_ned = {0.0, 0.0, -5.0};
    w.battery_pct = 90.0;
    p.target_ned = {12.0, 12.0, -5.0};
    d = uav::verify_safety(w, p, nfzs);
    assert(!d.approved && d.enforced_mode == uav::MissionMode::AVOID_OR_HOLD);

    w.gnss_spoof_detected = true;
    p.target_ned = {2.0, 0.0, -5.0};
    d = uav::verify_safety(w, p);
    assert(!d.approved && d.enforced_mode == uav::MissionMode::AVOID_OR_HOLD);

    std::cout << "All 6 C++20 onboard tests passed.\n";
    return 0;
}
