#include "ThermalDwellCalib.hpp"
#include "ThermalDwellAccumulator.hpp"

#include "libslic3r/GCodeWriter.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/Flow.hpp"
#include "libslic3r/calib.hpp"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <locale>
#include <sstream>

namespace Slic3r {
namespace ThermalDwell {

namespace {

const double PI_ = 3.14159265358979323846;

// Centre-to-centre spacing of two touching extrusions (the slic3r flow model): the rounded
// ends overlap, so it is a little less than the width.
double line_spacing(double width, double height) { return width - height * (1.0 - PI_ / 4.0); }
// Cross-section of one extrusion [mm^2].
double line_area(double width, double height) { return height * line_spacing(width, height); }

// Seven-segment style digits as pen strokes on a 1 x 2 grid (x: 0..1, y: 0..2).
struct Stroke { std::vector<std::pair<double, double>> pts; };
std::vector<Stroke> digit_strokes(char c)
{
    switch (c) {
    case '0': return { { { {0,0},{0,2},{1,2},{1,0},{0,0} } } };
    case '1': return { { { {1,0},{1,2} } } };
    case '2': return { { { {0,2},{1,2},{1,1},{0,1},{0,0},{1,0} } } };
    case '3': return { { { {0,2},{1,2},{1,0},{0,0} } }, { { {0,1},{1,1} } } };
    case '4': return { { { {0,2},{0,1},{1,1} } }, { { {1,2},{1,0} } } };
    case '5': return { { { {1,2},{0,2},{0,1},{1,1},{1,0},{0,0} } } };
    case '6': return { { { {1,2},{0,2},{0,0},{1,0},{1,1},{0,1} } } };
    case '7': return { { { {0,2},{1,2},{1,0} } } };
    case '8': return { { { {0,1},{0,2},{1,2},{1,0},{0,0},{0,1},{1,1} } } };
    case '9': return { { { {1,1},{0,1},{0,2},{1,2},{1,0},{0,0} } } };
    default:  return {};
    }
}

// In-line digits: one unbroken walk per digit over the seven-segment corners, from the
// bottom-left corner to the bottom-right one, both on the ruled line (so the line itself is
// every digit's bottom bar). Corners: 0 BL, 1 BR, 2 ML, 3 MR, 4 TL, 5 TR, i.e. x = id % 2,
// y = id / 2. Each walk is the shortest that covers the digit's segments; segments walked
// twice simply print bolder.
std::vector<int> digit_walk(char c)
{
    switch (c) {
    case '0': return { 0, 1, 3, 5, 4, 2, 0, 1 };
    case '1': return { 0, 1, 3, 5, 3, 1 };
    case '2': return { 0, 2, 3, 5, 4, 5, 3, 2, 0, 1 };
    case '3': return { 0, 1, 3, 2, 3, 5, 4, 5, 3, 1 };
    case '4': return { 0, 1, 3, 5, 3, 2, 4, 2, 3, 1 };
    case '5': return { 0, 1, 3, 2, 4, 5, 4, 2, 3, 1 };
    case '6': return { 0, 1, 0, 2, 4, 5, 4, 2, 3, 1 };
    case '7': return { 0, 1, 3, 5, 4, 5, 3, 1 };
    case '8': return { 0, 1, 0, 2, 3, 2, 4, 5, 3, 1 };
    case '9': return { 0, 1, 3, 2, 4, 5, 3, 1 };
    default:  return { 0, 1 };
    }
}

int pick_step(double pitch, double min_distance)
{
    static const int series[] = { 1, 2, 5, 10, 20, 50, 100, 200, 500, 1000 };
    for (int n : series)
        if (n * pitch >= min_distance)
            return n;
    return 1000;
}

// Builds the op list and keeps the running totals.
struct Builder
{
    CalibPlan &plan;
    CalibPhase phase{ CalibPhase::Setup };
    double x{ 0.0 }, y{ 0.0 };

    void comment(const std::string &text)
    {
        CalibOp op; op.type = CalibOp::Type::Comment; op.phase = phase; op.text = text;
        plan.ops.push_back(op);
    }
    void geometry(double width, double height)
    {
        CalibOp op; op.type = CalibOp::Type::Geometry; op.phase = phase; op.width = width; op.height = height;
        plan.ops.push_back(op);
    }
    void simple(CalibOp::Type type, int value = 0)
    {
        CalibOp op; op.type = type; op.phase = phase; op.value = value;
        plan.ops.push_back(op);
    }
    void travel_z(double z)
    {
        CalibOp op; op.type = CalibOp::Type::TravelZ; op.phase = phase; op.z = z;
        plan.ops.push_back(op);
    }
    void travel_xy(double tx, double ty)
    {
        CalibOp op; op.type = CalibOp::Type::TravelXY; op.phase = phase; op.x = tx; op.y = ty;
        plan.ops.push_back(op);
        x = tx; y = ty;
    }
    // Retract, hop, travel, drop to z, unretract.
    void move_to(double tx, double ty, double z, double hop)
    {
        simple(CalibOp::Type::Retract);
        travel_z(z + hop);
        travel_xy(tx, ty);
        travel_z(z);
        simple(CalibOp::Type::Unretract);
    }
    // `area` = filament volume fed per mm of travel [mm^2]; `flow` [mm^3/s] sets the speed.
    void extrude(double tx, double ty, double area, double flow, int unit = -1)
    {
        const double len = std::hypot(tx - x, ty - y);
        if (len <= 0.0)
            return;
        CalibOp op; op.type = CalibOp::Type::Extrude; op.phase = phase; op.unit = unit;
        op.x = tx; op.y = ty;
        op.speed  = flow / area;
        op.volume = len * area;
        plan.ops.push_back(op);
        plan.extrusion_time += len / op.speed;
        plan.volume += op.volume;
        x = tx; y = ty;
    }
};

std::string fmt(const char *format, ...)
{
    char buf[512];
    va_list args;
    va_start(args, format);
    vsnprintf(buf, sizeof(buf), format, args);
    va_end(args);
    return buf;
}

} // namespace

// ------------------------------------------------------------------------------------------

CalibPlan plan_calibration(const CalibParams &p)
{
    CalibPlan plan;
    auto fail = [&plan](const std::string &why) { plan.ops.clear(); plan.error = why; return plan; };

    if (! (p.flow > 0.0))
        return fail("The flow must be greater than 0.");
    if (! (p.line_time > 0.0))
        return fail("The time per line must be greater than 0.");
    if (! (p.max_time >= p.line_time))
        return fail("The maximum time must be at least the time per line.");
    if (! (p.unit_gap >= 0.0))
        return fail("The gap between lines must not be negative.");
    if (! (p.line_width > 0.0) || ! (p.layer_height > 0.0) || ! (p.nozzle_diameter > 0.0) || ! (p.filament_diameter > 0.0) || ! (p.flow_ratio > 0.0))
        return fail("Invalid line width, layer height, nozzle diameter, filament diameter or flow ratio.");
    if (! (line_spacing(p.line_width, p.layer_height) > 0.0))
        return fail("The line width is too small for the layer height.");

    // Probe flows: positive, capped to the filament's volumetric limit, ascending, unique.
    for (double q : p.probe_flows) {
        if (! (q > 0.0))
            continue;
        if (p.max_volumetric_speed > 0.0)
            q = std::min(q, p.max_volumetric_speed);
        plan.probe_flows.push_back(q);
    }
    std::sort(plan.probe_flows.begin(), plan.probe_flows.end());
    plan.probe_flows.erase(std::unique(plan.probe_flows.begin(), plan.probe_flows.end(),
        [](double a, double b) { return std::abs(a - b) < 1e-6; }), plan.probe_flows.end());
    if (plan.probe_flows.empty())
        return fail("At least one probe flow greater than 0 is needed.");
    const int n_probe = int(plan.probe_flows.size());

    // --- geometry of the three kinds of line ---
    const double w   = p.line_width;
    const double h   = p.layer_height;
    const double s   = line_spacing(w, h);
    const double a_r = line_area(w, h) * p.flow_ratio;        // ruler: fed mm^3 per mm
    const double w_w = 1.5 * p.nozzle_diameter;               // witness line
    const double h_w = 0.75 * p.nozzle_diameter;
    const double a_w = line_area(w_w, h_w) * p.flow_ratio;
    const double w_l = p.nozzle_diameter;                     // labels and ticks
    const double a_l = line_area(w_l, h_w) * p.flow_ratio;
    const double label_flow = a_l * 30.0;                     // 30 mm/s
    const double hop = 0.6;

    plan.filament_area = PI_ * p.filament_diameter * p.filament_diameter / 4.0;
    plan.ruler_z   = h;
    plan.witness_z = h_w;
    plan.unit_time = p.line_time;
    plan.pass_spacing = s;

    const int    n  = int(std::ceil(p.max_time / p.line_time - 1e-9));
    const double v  = p.flow / a_r;                           // nozzle speed on the ruler
    const double lu = v * p.line_time;                        // path length of one time unit
    plan.units = n;
    plan.ruler_speed = v;

    // --- layout along X: [labels][ticks][ruler ............] ---
    const double x_l = p.bed_min_x + p.margin;
    const double x_r = p.bed_max_x - p.margin;
    const double y_f = p.bed_min_y + p.margin;                // front = door edge
    const double y_b = p.bed_max_y - p.margin;                // back = flush edge
    const double digit_w = 2.5, digit_h = 5.0, digit_pitch = 3.5;
    const int    n_digits = int(std::to_string(std::lround(n * p.line_time)).size());
    const double label_w  = n_digits * digit_pitch - (digit_pitch - digit_w);
    const double tick_x1  = x_l + label_w + 3.0;              // ticks end here
    const double x0       = tick_x1 + 1.0 + w / 2.0;          // first ruler centreline X
    const double l_max    = x_r - w / 2.0 - x0;
    if (l_max < 40.0)
        return fail("The bed is too narrow for the test.");

    // --- the two ruler layouts ---
    const bool   marks    = p.mark_interval > 0.0;
    const double glyph_w  = 1.8, glyph_h = 3.0, glyph_gap = 0.8; // in-line digits
    int    k = 1;
    double pitch = 0.0, lx = 0.0;
    if (marks) {
        // Passes are spaced for the digits standing on them and span a fixed X length; the
        // numbers written by the line are the time scale.
        const double sp = glyph_h + w + 0.6;
        pitch = sp + p.unit_gap;
        lx    = std::min(l_max, lu - pitch);
        plan.pass_spacing = sp;
    } else {
        // The fewest passes per unit that keep one pass within the bed.
        for (;; ++k) {
            pitch = k * s + p.unit_gap;
            lx    = (lu - pitch) / k;
            if (lx <= l_max)
                break;
            if (k >= 500)
                return fail("The flow is too high for the time per line. Reduce the time per line.");
        }
    }
    if (lx < 10.0)
        return fail(fmt("One line would be only %.1f mm long. Increase the time per line (or the flow).", std::max(lx, 0.0)));
    plan.passes = k;
    plan.line_length = lx;
    plan.unit_pitch = pitch;

    // --- layout along Y: reference witness, ruler, probe witness ---
    const double y_ref = y_f + w_w / 2.0;
    const double y_r0  = y_f + w_w + 2.0 + w / 2.0;           // first ruler pass
    const double seg   = std::min(40.0, (l_max - w_w) / (2.0 * n_probe)); // witness step length
    if (seg < 8.0)
        return fail("Too many probe flows for the bed width.");
    const char *fit_hint = marks
        ? "Reduce the maximum time, or set the time mark interval to 0 for the solid pattern, which holds far more."
        : "Reduce the maximum time or increase the time per line.";
    if (! marks) {
        const double y_last = y_r0 + n * pitch + 2.0 + w_w;   // back edge of the probe witness
        if (y_last > y_b) {
            const int fit = int(std::floor((y_b - w_w - 2.0 - y_r0) / pitch));
            return fail(fmt("The test does not fit on the bed: %d lines are needed but only %d fit (%.0f s). %s",
                            n, std::max(fit, 0), std::max(fit, 0) * p.line_time, fit_hint));
        }
    }

    Builder b{ plan };
    b.simple(CalibOp::Type::Fan, std::clamp(p.fan_percent, 0, 100));

    // --- scale at the side (plain layout only): tick marks and elapsed seconds ---
    if (! marks) {
        plan.label_every = pick_step(pitch, digit_h + 1.5);
        plan.tick_every  = plan.label_every;
        if (plan.label_every % 5 == 0 && (plan.label_every / 5) * pitch >= 1.5)
            plan.tick_every = plan.label_every / 5;
        else if (plan.label_every % 2 == 0 && (plan.label_every / 2) * pitch >= 1.5)
            plan.tick_every = plan.label_every / 2;

        b.phase = CalibPhase::Label;
        b.comment("THERMAL_DWELL_CALIB_PHASE name=scale");
        b.geometry(w_l, h_w);
        for (int u = 0; u <= n; u += plan.tick_every) {
            const double yu    = y_r0 + u * pitch;
            const bool   major = u % plan.label_every == 0;
            if (major) {
                const std::string text = std::to_string(std::lround(u * p.line_time));
                double dx = x_l + label_w - double(text.size()) * digit_pitch + (digit_pitch - digit_w); // right-aligned
                for (char c : text) {
                    for (const Stroke &st : digit_strokes(c)) {
                        b.move_to(dx + st.pts.front().first * digit_w, yu - digit_h / 2.0 + st.pts.front().second * digit_h / 2.0, h_w, hop);
                        for (size_t i = 1; i < st.pts.size(); ++i)
                            b.extrude(dx + st.pts[i].first * digit_w, yu - digit_h / 2.0 + st.pts[i].second * digit_h / 2.0, a_l, label_flow);
                    }
                    dx += digit_pitch;
                }
            }
            b.move_to(major ? tick_x1 - 2.0 : tick_x1 - 1.0, yu, h_w, hop);
            b.extrude(tick_x1, yu, a_l, label_flow);
        }
    }

    // --- reference witness: stepped flow, right to left, ending beside the ruler start ---
    b.phase = CalibPhase::Reference;
    b.comment("THERMAL_DWELL_CALIB_PHASE name=reference");
    b.geometry(w_w, h_w);
    {
        const double x_end = x0 + (w_w - w) / 2.0;
        b.move_to(x_end + n_probe * seg, y_ref, h_w, hop);
        for (int i = 0; i < n_probe; ++i)
            b.extrude(x_end + (n_probe - 1 - i) * seg, y_ref, a_w, plan.probe_flows[i]);
    }

    // --- the ruler: no retraction from here to the end of the probe ---
    b.phase = CalibPhase::Ruler;
    b.travel_xy(x0, y_r0);
    b.travel_z(h);
    b.comment("THERMAL_DWELL_CALIB_PHASE name=ruler");
    b.geometry(w, h);
    double y_top = y_r0; // highest point the ruler reaches
    if (! marks) {
        double dir = 1.0;
        for (int u = 0; u < n; ++u) {
            b.comment(fmt("THERMAL_DWELL_CALIB_LINE n=%d t=%g", u + 1, u * p.line_time));
            for (int pass = 0; pass < k; ++pass) {
                b.extrude(b.x + dir * lx, b.y, a_r, p.flow, u);
                dir = -dir;
                // The short Y step belongs to the unit, so every unit takes exactly line_time.
                b.extrude(b.x, y_r0 + u * pitch + (pass + 1 < k ? (pass + 1) * s : pitch), a_r, p.flow, u);
            }
        }
        y_top = b.y;
    } else {
        // Walk the path by length: at constant speed, path length is time. `done` is the
        // length extruded so far; mark m is due at length v * m * mark_interval.
        const double total = v * n * p.line_time;
        double done = 0.0;
        long   m    = 1;
        double dir  = 1.0;
        int    pass = 0;
        // Straight move along the pass, clipped to what is left of the test.
        auto straight = [&](double len) {
            len = std::min(len, total - done);
            if (len > 1e-9) {
                b.extrude(b.x + dir * len, b.y, a_r, p.flow, pass);
                done += len;
            }
        };
        while (total - done > 1e-6) {
            if (b.y + glyph_h + 2.0 + w_w + w > y_b)
                return fail(fmt("The test does not fit on the bed: only about %.0f s of the %.0f s fit. %s",
                                std::floor(done / v), n * p.line_time, fit_hint));
            b.comment(fmt("THERMAL_DWELL_CALIB_LINE n=%d t=%.1f", pass + 1, done / v));
            double room = lx; // X length left on this pass
            while (room > 1e-9 && total - done > 1e-6) {
                const double due = v * m * p.mark_interval - done;
                if (due < -1e-6) { ++m; continue; }      // fell into a Y step: not drawn
                if (due >= room) { straight(room); room = 0.0; break; }
                straight(due);
                room -= due;
                const std::string text = std::to_string(std::lround(m * p.mark_interval));
                const double text_w = double(text.size()) * glyph_w + double(text.size() - 1) * glyph_gap;
                if (text_w + 1.0 <= room && total - done > 1e-6) {
                    // The number, written left to right in bed coordinates whichever way the
                    // pass runs: on a pass towards -X the same walk is followed backwards.
                    std::vector<std::pair<double, double>> pts;
                    double cx = 0.0;
                    for (char c : text) {
                        for (int vtx : digit_walk(c))
                            pts.emplace_back(cx + (vtx % 2) * glyph_w, (vtx / 2) * glyph_h / 2.0);
                        cx += glyph_w + glyph_gap;
                    }
                    const double origin_x = dir > 0.0 ? b.x : b.x - text_w;
                    const double base_y   = b.y;
                    if (dir < 0.0)
                        std::reverse(pts.begin(), pts.end());
                    b.comment(fmt("THERMAL_DWELL_CALIB_MARK t=%s", text.c_str()));
                    for (const auto &pt : pts) {
                        const double before = std::hypot(origin_x + pt.first - b.x, base_y + pt.second - b.y);
                        b.extrude(origin_x + pt.first, base_y + pt.second, a_r, p.flow, pass);
                        done += before;
                    }
                    room -= text_w;
                    ++plan.marks;
                    y_top = std::max(y_top, base_y + glyph_h);
                }
                ++m;
            }
            if (total - done <= 1e-6)
                break;
            // Step to the next pass (part of the timed path).
            const double step = std::min(pitch, total - done);
            b.extrude(b.x, b.y + step, a_r, p.flow, pass);
            done += step;
            dir = -dir;
            ++pass;
        }
        plan.units = pass + 1;
        y_top = std::max(y_top, b.y);
    }

    // --- probe witness: straight on from the ruler, stepped flow ---
    const double y_probe = y_top + 2.0 + w_w / 2.0;
    if (y_probe + w_w / 2.0 > y_b)
        return fail(std::string("The test does not fit on the bed. ") + fit_hint);
    b.phase = CalibPhase::Probe;
    b.comment(fmt("THERMAL_DWELL_CALIB_PHASE name=probe t=%g", n * p.line_time));
    b.travel_z(h_w);
    b.travel_xy(b.x, y_probe);
    b.geometry(w_w, h_w);
    {
        const double total = n_probe * seg;
        const double dir = (b.x - total >= x0 - 1e-6) ? -1.0 : 1.0; // room is guaranteed on one side
        for (int i = 0; i < n_probe; ++i)
            b.extrude(b.x + dir * seg, y_probe, a_w, plan.probe_flows[i]);
    }

    b.phase = CalibPhase::Finish;
    b.comment("THERMAL_DWELL_CALIB_PHASE name=end");
    b.simple(CalibOp::Type::Retract);
    b.travel_z(h_w + 5.0);

    plan.min_x = marks ? x0 - w / 2.0 : x_l;
    plan.max_x = std::max(x0 + lx, x0 + w_w / 2.0 + 2.0 * n_probe * seg) + w_w / 2.0;
    plan.min_y = marks ? y_f : std::min(y_f, y_r0 - digit_h / 2.0);
    plan.max_y = std::max(y_probe + w_w / 2.0, marks ? 0.0 : y_r0 + n * pitch + digit_h / 2.0);

    // The config echo goes first; it is written last because the mark layout only knows its
    // line count once the path has been walked.
    {
        std::string probes;
        for (int i = 0; i < n_probe; ++i)
            probes += fmt("%s%g", i ? "/" : "", plan.probe_flows[i]);
        CalibOp op;
        op.type = CalibOp::Type::Comment;
        op.text = fmt("THERMAL_DWELL_CALIB_CONFIG flow=%g line_time=%g max_time=%g units=%d passes=%d "
                      "line_length=%.3f pitch=%.3f speed=%.4f mark_interval=%g marks=%d probe=%s fan=%d",
                      p.flow, p.line_time, n * p.line_time, plan.units, k, lx, pitch, v,
                      marks ? p.mark_interval : 0.0, plan.marks, probes.c_str(), p.fan_percent);
        plan.ops.insert(plan.ops.begin(), op);
    }
    return plan;
}

// ------------------------------------------------------------------------------------------

std::string emit_calibration_gcode(const CalibPlan &plan, GCodeWriter &writer, const CalibEmitOptions &opt)
{
    std::string out;
    if (! plan.error.empty())
        return out;

    const Vec2f  offset = writer.get_xy_offset();
    const auto   pt = [&offset](const CalibOp &op) { return Vec2d(op.x + offset.x(), op.y + offset.y()); };
    double       last_speed = -1.0; // mm/s of the previous extrusion; < 0 forces a new F
    char         buf[128];

    if (opt.nozzle_temperature > 0)
        out += writer.set_temperature((unsigned int)opt.nozzle_temperature, false);

    for (const CalibOp &op : plan.ops) {
        switch (op.type) {
        case CalibOp::Type::Comment:
            out += ";" + op.text + "\n";
            break;
        case CalibOp::Type::Geometry:
            if (! opt.height_tag.empty()) {
                snprintf(buf, sizeof(buf), ";%s%g\n", opt.height_tag.c_str(), op.height);
                out += buf;
            }
            if (! opt.width_tag.empty()) {
                snprintf(buf, sizeof(buf), ";%s%g\n", opt.width_tag.c_str(), op.width);
                out += buf;
            }
            break;
        case CalibOp::Type::TravelXY:
            out += writer.travel_to_xy(pt(op));
            last_speed = -1.0;
            break;
        case CalibOp::Type::TravelZ:
            out += writer.travel_to_z(op.z + opt.z_offset, std::string(), true);
            last_speed = -1.0;
            break;
        case CalibOp::Type::Extrude:
            if (std::abs(op.speed - last_speed) > 1e-9) {
                out += writer.set_speed(op.speed * 60.0);
                last_speed = op.speed;
            }
            out += writer.extrude_to_xy(pt(op), op.volume / plan.filament_area);
            break;
        case CalibOp::Type::Retract:
            out += writer.retract();
            last_speed = -1.0;
            break;
        case CalibOp::Type::Unretract:
            out += writer.unretract();
            last_speed = -1.0;
            break;
        case CalibOp::Type::Fan:
            out += writer.set_fan((unsigned int)op.value);
            break;
        }
    }
    return out;
}

// ------------------------------------------------------------------------------------------

namespace {

// A float from a scalar, vector or nullable-vector option; `def` when absent or nil.
double config_float(const DynamicPrintConfig &config, const char *key, size_t idx, double def)
{
    const ConfigOption *opt = config.option(key);
    double value = def;
    if (opt == nullptr)
        return def;
    if (auto *f = dynamic_cast<const ConfigOptionFloat*>(opt))
        value = f->value;
    else if (auto *fs = dynamic_cast<const ConfigOptionFloats*>(opt))
        value = fs->values.empty() ? def : fs->get_at(idx);
    else if (auto *fn = dynamic_cast<const ConfigOptionFloatsNullable*>(opt))
        value = fn->values.empty() ? def : fn->get_at(idx);
    else if (auto *i = dynamic_cast<const ConfigOptionInt*>(opt))
        value = i->value;
    else if (auto *is = dynamic_cast<const ConfigOptionInts*>(opt))
        value = is->values.empty() ? def : is->get_at(idx);
    return std::isfinite(value) ? value : def;
}

} // namespace

CalibParams make_calib_params(const DynamicPrintConfig &config, const Calib_Params &calib)
{
    CalibParams p;
    p.flow      = calib.start;
    p.line_time = calib.step;
    p.max_time  = calib.end;
    p.unit_gap  = calib.thermal_dwell_line_gap;
    p.mark_interval = calib.thermal_dwell_mark_interval;
    if (! calib.thermal_dwell_probe_flows.empty())
        p.probe_flows = calib.thermal_dwell_probe_flows;

    if (auto *area = config.option<ConfigOptionPoints>("printable_area"); area != nullptr && ! area->values.empty()) {
        p.bed_min_x = p.bed_max_x = area->values.front().x();
        p.bed_min_y = p.bed_max_y = area->values.front().y();
        for (const Vec2d &v : area->values) {
            p.bed_min_x = std::min(p.bed_min_x, v.x()); p.bed_max_x = std::max(p.bed_max_x, v.x());
            p.bed_min_y = std::min(p.bed_min_y, v.y()); p.bed_max_y = std::max(p.bed_max_y, v.y());
        }
    }
    p.nozzle_diameter   = config_float(config, "nozzle_diameter", 0, 0.4);
    p.filament_diameter = config_float(config, "filament_diameter", 0, 1.75);
    p.flow_ratio        = config_float(config, "filament_flow_ratio", 0, 1.0) * config_float(config, "print_flow_ratio", 0, 1.0);
    p.layer_height      = config_float(config, "initial_layer_print_height", 0, 0.2);
    p.max_volumetric_speed = config_float(config, "filament_max_volumetric_speed", 0, 0.0);

    double width = 0.0;
    if (config.option("line_width") != nullptr)
        width = config.get_abs_value("line_width", p.nozzle_diameter);
    if (width <= 0.0)
        width = Flow::auto_extrusion_width(frPerimeter, float(p.nozzle_diameter));
    p.line_width = width;

    p.fan_percent = calib.thermal_dwell_fan_percent >= 0
        ? calib.thermal_dwell_fan_percent
        : int(std::lround(config_float(config, "fan_max_speed", 0, 100.0)));
    return p;
}

// ------------------------------------------------------------------------------------------

double calibration_safe_seconds(double clean_seconds, bool defect_seen, double factor)
{
    if (! (clean_seconds > 0.0))
        return 0.0;
    return defect_seen ? clean_seconds * factor : clean_seconds;
}

std::string merge_calibration_entry(const std::string &table, double flow, double seconds)
{
    CalibrationTable entries = parse_calibration_table(table);
    if (flow > 0.0 && seconds > 0.0) {
        const float q = float(flow);
        auto it = std::find_if(entries.begin(), entries.end(),
            [q](const std::pair<float, float> &e) { return std::abs(e.first - q) < 1e-4f; });
        if (it != entries.end())
            it->second = float(seconds);
        else {
            entries.emplace_back(q, float(seconds));
            std::sort(entries.begin(), entries.end());
        }
    }
    return entries.empty() ? std::string() : format_calibration_table(entries);
}

std::vector<double> parse_number_list(const std::string &text)
{
    // Keep digits and the decimal point, turn everything else into a separator, and read with
    // the classic locale so a comma-decimal system locale cannot change the meaning.
    std::string clean = text;
    for (char &c : clean)
        if (! ((c >= '0' && c <= '9') || c == '.'))
            c = ' ';
    std::istringstream in(clean);
    in.imbue(std::locale::classic());
    std::vector<double> out;
    std::string token;
    while (in >> token) {
        std::istringstream one(token);
        one.imbue(std::locale::classic());
        double value = 0.0;
        if (one >> value && value > 0.0 && std::isfinite(value))
            out.push_back(value);
    }
    return out;
}

} // namespace ThermalDwell
} // namespace Slic3r
