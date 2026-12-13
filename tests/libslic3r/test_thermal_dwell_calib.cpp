#include <catch2/catch_all.hpp>

#include "libslic3r/GCode/ThermalDwellCalib.hpp"
#include "libslic3r/GCodeWriter.hpp"

#include <cmath>
#include <map>
#include <string>
#include <vector>

using namespace Slic3r::ThermalDwell;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;
using Catch::Matchers::ContainsSubstring;

// Unit tests for the thermal dwell guard calibration test print ("time ruler",
// docs/thermal_dwell_guard/STAGE4.md §6). The planner is pure, so the tests replay its move
// list and check the properties the test print relies on.

namespace {

// One extrusion of the plan with its start point, length and duration resolved.
struct Seg
{
    CalibPhase phase;
    int        unit;
    double     x0, y0, x1, y1;
    double     length;
    double     time;
    double     volume;
};

std::vector<Seg> replay(const CalibPlan &plan)
{
    std::vector<Seg> segs;
    double x = 0.0, y = 0.0;
    for (const CalibOp &op : plan.ops) {
        if (op.type == CalibOp::Type::TravelXY) {
            x = op.x; y = op.y;
        } else if (op.type == CalibOp::Type::Extrude) {
            Seg s{ op.phase, op.unit, x, y, op.x, op.y, std::hypot(op.x - x, op.y - y), 0.0, op.volume };
            s.time = s.length / op.speed;
            segs.push_back(s);
            x = op.x; y = op.y;
        }
    }
    return segs;
}

CalibParams default_params()
{
    CalibParams p; // 256 x 256 bed, 0.42 x 0.2 lines, flow 0.5, 20 s lines, 600 s
    p.mark_interval = 0.0; // the plain layout: equal-time lines, scale at the side
    return p;
}

// The layout where the line writes the elapsed seconds into itself.
CalibParams mark_params()
{
    CalibParams p;
    p.mark_interval = 10.0;
    p.max_time = 300.0;
    return p;
}

} // namespace

TEST_CASE("Thermal dwell calib: every time unit takes exactly the line time", "[ThermalDwell][ThermalDwellCalib]")
{
    const CalibParams p = default_params();
    const CalibPlan plan = plan_calibration(p);
    REQUIRE(plan.error.empty());
    REQUIRE(plan.units == 30);
    REQUIRE(plan.passes == 1);

    std::map<int, double> unit_time;
    double total = 0.0;
    for (const Seg &s : replay(plan)) {
        if (s.phase != CalibPhase::Ruler)
            continue;
        REQUIRE(s.unit >= 0);
        // Constant flow on every ruler move, the short Y steps included.
        REQUIRE_THAT(s.volume / s.time, WithinRel(p.flow, 1e-9));
        unit_time[s.unit] += s.time;
        total += s.time;
    }
    REQUIRE(int(unit_time.size()) == plan.units);
    for (const auto &kv : unit_time) {
        DYNAMIC_SECTION("unit " << kv.first) {
            REQUIRE_THAT(kv.second, WithinAbs(p.line_time, 1e-6));
        }
    }
    REQUIRE_THAT(total, WithinAbs(600.0, 1e-4));
}

TEST_CASE("Thermal dwell calib: straight X lines, short Y steps, front to back", "[ThermalDwell][ThermalDwellCalib]")
{
    const CalibParams p = default_params();
    const CalibPlan plan = plan_calibration(p);
    REQUIRE(plan.error.empty());

    int    x_lines = 0;
    double last_y = -1e9;
    double first_y = 0.0;
    for (const Seg &s : replay(plan)) {
        if (s.phase != CalibPhase::Ruler)
            continue;
        const bool along_x = std::abs(s.y1 - s.y0) < 1e-9;
        const bool along_y = std::abs(s.x1 - s.x0) < 1e-9;
        REQUIRE((along_x || along_y));
        if (along_x) {
            if (x_lines == 0)
                first_y = s.y0;
            ++x_lines;
            REQUIRE_THAT(s.length, WithinAbs(plan.line_length, 1e-9));
            REQUIRE(s.y0 > last_y); // every line further from the door than the one before
            last_y = s.y0;
        } else {
            REQUIRE(s.y1 > s.y0);   // steps only towards the back
            REQUIRE(s.length <= plan.unit_pitch + 1e-9);
        }
    }
    REQUIRE(x_lines == plan.units * plan.passes);
    // The ruler starts at the door (front) edge of the usable area ...
    REQUIRE(first_y < p.bed_min_y + p.margin + 5.0);
    // ... and consecutive lines are one pitch apart: a linear scale.
    REQUIRE_THAT(last_y - first_y, WithinAbs((plan.units - 1) * plan.unit_pitch, 1e-6));
    // Near-solid by default: pitch = line spacing + gap.
    REQUIRE_THAT(plan.unit_pitch, WithinAbs(plan.pass_spacing + p.unit_gap, 1e-9));
}

TEST_CASE("Thermal dwell calib: a high flow turns a line into a block of passes", "[ThermalDwell][ThermalDwellCalib]")
{
    CalibParams p = default_params();
    p.flow = 2.0;      // ~26.5 mm/s -> ~530 mm per 20 s, longer than the bed
    p.max_time = 300.0;
    const CalibPlan plan = plan_calibration(p);
    REQUIRE(plan.error.empty());
    REQUIRE(plan.passes > 1);
    REQUIRE(plan.line_length <= (p.bed_max_x - p.bed_min_x) - 2.0 * p.margin);
    REQUIRE_THAT(plan.unit_pitch, WithinAbs(plan.passes * plan.pass_spacing + p.unit_gap, 1e-9));

    std::map<int, double> unit_time;
    for (const Seg &s : replay(plan))
        if (s.phase == CalibPhase::Ruler)
            unit_time[s.unit] += s.time;
    REQUIRE(int(unit_time.size()) == plan.units);
    for (const auto &kv : unit_time) {
        DYNAMIC_SECTION("unit " << kv.first) {
            REQUIRE_THAT(kv.second, WithinAbs(p.line_time, 1e-6));
        }
    }
}

TEST_CASE("Thermal dwell calib: everything stays inside the bed margins", "[ThermalDwell][ThermalDwellCalib]")
{
    const double flow = GENERATE(0.1, 0.5, 1.0, 2.0);
    CalibParams p = default_params();
    p.flow = flow;
    p.max_time = 300.0;
    const CalibPlan plan = plan_calibration(p);
    REQUIRE(plan.error.empty());
    const double eps = 1.0; // half a witness line width may overhang the centreline limits
    for (const CalibOp &op : plan.ops) {
        if (op.type != CalibOp::Type::TravelXY && op.type != CalibOp::Type::Extrude)
            continue;
        REQUIRE(op.x >= p.bed_min_x + p.margin - eps);
        REQUIRE(op.x <= p.bed_max_x - p.margin + eps);
        REQUIRE(op.y >= p.bed_min_y + p.margin - eps);
        REQUIRE(op.y <= p.bed_max_y - p.margin + eps);
    }
    REQUIRE(plan.min_x < plan.max_x);
    REQUIRE(plan.min_y < plan.max_y);
}

TEST_CASE("Thermal dwell calib: no retraction from the ruler start to the end of the probe", "[ThermalDwell][ThermalDwellCalib]")
{
    const CalibPlan plan = plan_calibration(default_params());
    REQUIRE(plan.error.empty());
    int retracts_in_test = 0;
    int probe_moves = 0;
    for (const CalibOp &op : plan.ops) {
        const bool in_test = op.phase == CalibPhase::Ruler || op.phase == CalibPhase::Probe;
        if (in_test && (op.type == CalibOp::Type::Retract || op.type == CalibOp::Type::Unretract))
            ++retracts_in_test;
        if (op.phase == CalibPhase::Probe && op.type == CalibOp::Type::Extrude)
            ++probe_moves;
    }
    REQUIRE(retracts_in_test == 0);
    REQUIRE(probe_moves == 4);
}

TEST_CASE("Thermal dwell calib: witness lines step through the probe flows", "[ThermalDwell][ThermalDwellCalib]")
{
    CalibParams p = default_params();
    p.probe_flows = { 8.0, 2.0, 30.0, 4.0, -1.0 };
    p.max_volumetric_speed = 12.0; // 30 is capped to 12
    const CalibPlan plan = plan_calibration(p);
    REQUIRE(plan.error.empty());
    REQUIRE(plan.probe_flows == std::vector<double>{ 2.0, 4.0, 8.0, 12.0 });

    for (CalibPhase phase : { CalibPhase::Reference, CalibPhase::Probe }) {
        std::vector<double> flows;
        for (const Seg &s : replay(plan))
            if (s.phase == phase)
                flows.push_back(s.volume / s.time);
        REQUIRE(flows.size() == 4);
        for (size_t i = 0; i < flows.size(); ++i)
            REQUIRE_THAT(flows[i], WithinRel(plan.probe_flows[i], 1e-9));
    }
}

TEST_CASE("Thermal dwell calib: seconds labels follow the scale", "[ThermalDwell][ThermalDwellCalib]")
{
    const CalibPlan plan = plan_calibration(default_params());
    REQUIRE(plan.error.empty());
    REQUIRE(plan.label_every >= 1);
    REQUIRE(plan.tick_every >= 1);
    REQUIRE(plan.label_every % plan.tick_every == 0);
    // Labels must not overlap: 5 mm digits.
    REQUIRE(plan.label_every * plan.unit_pitch >= 5.0);
    int label_moves = 0;
    for (const CalibOp &op : plan.ops)
        if (op.phase == CalibPhase::Label && op.type == CalibOp::Type::Extrude)
            ++label_moves;
    REQUIRE(label_moves > 0);
}

TEST_CASE("Thermal dwell calib: bad input and tests that do not fit are refused", "[ThermalDwell][ThermalDwellCalib]")
{
    SECTION("zero flow") {
        CalibParams p = default_params();
        p.flow = 0.0;
        const CalibPlan plan = plan_calibration(p);
        REQUIRE_FALSE(plan.error.empty());
        REQUIRE(plan.ops.empty());
    }
    SECTION("more time than the bed holds") {
        CalibParams p = default_params();
        p.max_time = 100000.0;
        const CalibPlan plan = plan_calibration(p);
        REQUIRE_THAT(plan.error, ContainsSubstring("does not fit"));
        REQUIRE(plan.ops.empty());
    }
    SECTION("a line too short to judge") {
        CalibParams p = default_params();
        p.flow = 0.05;
        p.line_time = 5.0; // ~3 mm of line
        const CalibPlan plan = plan_calibration(p);
        REQUIRE_THAT(plan.error, ContainsSubstring("Increase the time per line"));
    }
    SECTION("maximum time below one line") {
        CalibParams p = default_params();
        p.max_time = 10.0;
        REQUIRE_FALSE(plan_calibration(p).error.empty());
    }
    SECTION("no probe flow") {
        CalibParams p = default_params();
        p.probe_flows.clear();
        REQUIRE_FALSE(plan_calibration(p).error.empty());
    }
}

TEST_CASE("Thermal dwell calib: a wider gap spreads the lines", "[ThermalDwell][ThermalDwellCalib]")
{
    CalibParams p = default_params();
    p.unit_gap = 3.0;
    p.max_time = 400.0;
    const CalibPlan plan = plan_calibration(p);
    REQUIRE(plan.error.empty());
    REQUIRE_THAT(plan.unit_pitch, WithinAbs(plan.pass_spacing + 3.0, 1e-9));
}

TEST_CASE("Thermal dwell calib: result helpers", "[ThermalDwell][ThermalDwellCalib]")
{
    SECTION("safe seconds") {
        REQUIRE_THAT(calibration_safe_seconds(200.0, true), WithinAbs(160.0, 1e-9));
        REQUIRE_THAT(calibration_safe_seconds(600.0, false), WithinAbs(600.0, 1e-9));
        REQUIRE_THAT(calibration_safe_seconds(0.0, true), WithinAbs(0.0, 1e-9));
    }
    SECTION("merge into an empty table") {
        REQUIRE(merge_calibration_entry("", 0.5, 160.0) == "0.5:160");
    }
    SECTION("merge keeps the table sorted and replaces an existing flow") {
        REQUIRE(merge_calibration_entry("0.5:45;2:120", 1.0, 70.0) == "0.5:45;1:70;2:120");
        REQUIRE(merge_calibration_entry("0.5:45;1:70;2:120", 1.0, 90.0) == "0.5:45;1:90;2:120");
    }
    SECTION("an invalid entry leaves the table alone") {
        REQUIRE(merge_calibration_entry("0.5:45", 0.0, 70.0) == "0.5:45");
        REQUIRE(merge_calibration_entry("", 1.0, 0.0).empty());
    }
    SECTION("number lists") {
        REQUIRE(parse_number_list("2, 4;8 12") == std::vector<double>{ 2.0, 4.0, 8.0, 12.0 });
        REQUIRE(parse_number_list("0.5") == std::vector<double>{ 0.5 });
        REQUIRE(parse_number_list("0, -3, abc").size() == 1); // only the 3 survives (sign is a separator)
        REQUIRE(parse_number_list("").empty());
    }
}

TEST_CASE("Thermal dwell calib: G-code emission", "[ThermalDwell][ThermalDwellCalib]")
{
    const CalibPlan plan = plan_calibration(default_params());
    REQUIRE(plan.error.empty());

    Slic3r::GCodeWriter writer;
    writer.set_extruders({ 0 });
    writer.set_extruder(0);

    CalibEmitOptions options;
    options.height_tag = "HEIGHT:";
    options.width_tag  = "WIDTH:";
    const std::string gcode = emit_calibration_gcode(plan, writer, options);

    REQUIRE_THAT(gcode, ContainsSubstring(";THERMAL_DWELL_CALIB_CONFIG flow=0.5 line_time=20 max_time=600 units=30 passes=1"));
    REQUIRE_THAT(gcode, ContainsSubstring(";THERMAL_DWELL_CALIB_PHASE name=ruler"));
    REQUIRE_THAT(gcode, ContainsSubstring(";THERMAL_DWELL_CALIB_LINE n=30 t=580"));
    REQUIRE_THAT(gcode, ContainsSubstring(";THERMAL_DWELL_CALIB_PHASE name=probe t=600"));
    REQUIRE_THAT(gcode, ContainsSubstring(";HEIGHT:0.2"));
    REQUIRE_THAT(gcode, ContainsSubstring(";WIDTH:0.42"));

    // The filament pushed through the writer equals the plan's volume.
    const double e_expected = plan.volume / plan.filament_area;
    // The plan ends retracted; the writer's tally differs by at most that one retraction length.
    REQUIRE_THAT(writer.filament()->used_filament(), WithinAbs(e_expected, 1.0));
}

TEST_CASE("Thermal dwell calib: in-line time marks sit at their exact time", "[ThermalDwell][ThermalDwellCalib]")
{
    const double flow = GENERATE(0.3, 0.5, 1.0, 2.0);
    CalibParams p = mark_params();
    p.flow = flow;
    const CalibPlan plan = plan_calibration(p);
    REQUIRE(plan.error.empty());
    REQUIRE(plan.marks > 0);

    // Replay the ruler: elapsed slow-flow time when each mark starts must equal its number.
    double x = 0.0, y = 0.0, elapsed = 0.0;
    int    marks_seen = 0;
    double worst = 0.0;
    bool   constant_flow = true;
    for (const CalibOp &op : plan.ops) {
        if (op.type == CalibOp::Type::TravelXY) {
            x = op.x; y = op.y;
        } else if (op.type == CalibOp::Type::Extrude) {
            const double len = std::hypot(op.x - x, op.y - y);
            if (op.phase == CalibPhase::Ruler) {
                const double t = len / op.speed;
                if (std::abs(op.volume / t - p.flow) > 1e-9 * p.flow)
                    constant_flow = false;
                elapsed += t;
            }
            x = op.x; y = op.y;
        } else if (op.type == CalibOp::Type::Comment && op.text.rfind("THERMAL_DWELL_CALIB_MARK t=", 0) == 0) {
            const double label = std::stod(op.text.substr(std::string("THERMAL_DWELL_CALIB_MARK t=").size()));
            worst = std::max(worst, std::abs(elapsed - label));
            ++marks_seen;
        }
    }
    REQUIRE(constant_flow);
    REQUIRE(marks_seen == plan.marks);
    REQUIRE_THAT(worst, WithinAbs(0.0, 1e-6));
    // The whole requested time is printed; a number being written at the end may run a little over.
    REQUIRE(elapsed >= p.max_time - 1e-6);
    REQUIRE(elapsed <= p.max_time + 30.0);
}

TEST_CASE("Thermal dwell calib: in-line marks keep one unbroken line inside the bed", "[ThermalDwell][ThermalDwellCalib]")
{
    CalibParams p = mark_params();
    const CalibPlan plan = plan_calibration(p);
    REQUIRE(plan.error.empty());

    int    retracts = 0;
    bool   in_ruler = false;
    bool   inside   = true;
    bool   contiguous = true;
    bool   forward  = true; // never back towards the door by more than a digit height
    double x = 0.0, y = 0.0, y_max = -1e9;
    for (const CalibOp &op : plan.ops) {
        if (op.phase != CalibPhase::Ruler) {
            if (op.type == CalibOp::Type::TravelXY || op.type == CalibOp::Type::Extrude) { x = op.x; y = op.y; }
            continue;
        }
        if (op.type == CalibOp::Type::Retract || op.type == CalibOp::Type::Unretract)
            ++retracts;
        if (op.type == CalibOp::Type::TravelXY) {
            if (in_ruler)
                contiguous = false; // a travel inside the ruler would interrupt the line
            x = op.x; y = op.y;
        }
        if (op.type == CalibOp::Type::Extrude) {
            in_ruler = true;
            if (op.x < p.bed_min_x + p.margin - 1.0 || op.x > p.bed_max_x - p.margin + 1.0 ||
                op.y < p.bed_min_y + p.margin - 1.0 || op.y > p.bed_max_y - p.margin + 1.0)
                inside = false;
            if (op.y < y_max - 3.0 - 1e-6)
                forward = false;
            y_max = std::max(y_max, op.y);
            x = op.x; y = op.y;
        }
    }
    REQUIRE(retracts == 0);
    REQUIRE(contiguous);
    REQUIRE(inside);
    REQUIRE(forward);
    // Passes are spaced for the 3 mm digits.
    REQUIRE(plan.unit_pitch >= 3.0 + p.line_width);
}

TEST_CASE("Thermal dwell calib: a mark layout that does not fit points to the solid pattern", "[ThermalDwell][ThermalDwellCalib]")
{
    CalibParams p = mark_params();
    p.flow = 2.0;
    p.max_time = 3000.0;
    const CalibPlan marked = plan_calibration(p);
    REQUIRE_THAT(marked.error, ContainsSubstring("mark interval to 0"));
    REQUIRE(marked.ops.empty());

    p.mark_interval = 0.0; // the same test fits as the near-solid pattern
    REQUIRE(plan_calibration(p).error.empty());
}
