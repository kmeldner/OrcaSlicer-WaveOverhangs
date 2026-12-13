#ifndef libslic3r_ThermalDwellCalib_hpp_
#define libslic3r_ThermalDwellCalib_hpp_

// Thermal dwell guard — the calibration test print ("time ruler").
// See docs/thermal_dwell_guard/STAGE4.md §6.
//
// The test extrudes continuously at ONE constant slow flow in a serpentine of long straight
// lines along X joined by short steps along Y. Every "time unit" (one line, or — when the
// flow is too high for one bed-length line — a narrow rectangle of a few close passes) takes
// exactly `line_time` seconds, so counting units from the start gives elapsed slow-flow time
// on a linear scale. The print starts at the front (door) edge of the bed and advances towards
// the back (flush) edge. Units sit at near-solid spacing (`unit_gap`) to fit the most time on
// the bed; tick marks and elapsed seconds are printed beside them. With `mark_interval` > 0 the
// line instead writes the elapsed seconds into itself every so many seconds (constant speed
// makes path length equal time), at the cost of wider pass spacing. A stepped-flow witness
// line is printed before the ruler (reference) and straight after it (probe).
//
// Two layers, like the guard itself:
//   * plan_calibration() is PURE (std only): parameters in, a list of abstract moves out. It is
//     unit-tested against synthetic parameters with nothing else linked.
//   * emit_calibration_gcode() turns a plan into G-code through a GCodeWriter, and
//     make_calib_params() fills the parameters from a print config. These are the adapters.

#include <string>
#include <vector>

namespace Slic3r {

class GCodeWriter;
class DynamicPrintConfig;
struct Calib_Params;

namespace ThermalDwell {

struct CalibParams
{
    // --- the test ---
    double flow{ 0.5 };        // constant slow flow of the ruler [mm^3/s of filament]
    double line_time{ 20.0 };  // seconds per time unit
    double max_time{ 600.0 };  // seconds of slow flow in total (rounded up to whole units)
    double unit_gap{ 0.2 };    // clear gap between time units [mm]; 0 = a solid sheet
    // > 0: every this many seconds the ruler line itself draws the elapsed seconds as
    // single-stroke digits standing on the line (no interruption of the extrusion). The passes
    // are then spaced for the digit height, each pass spans a fixed X length, and the numbers —
    // not the line count — are the exact time scale. 0: plain lines, scale printed at the side.
    double mark_interval{ 10.0 };
    std::vector<double> probe_flows{ 2.0, 4.0, 8.0, 12.0 }; // witness line steps [mm^3/s]
    int    fan_percent{ 100 }; // part cooling fan during the test

    // --- machine / filament (make_calib_params fills these from the config) ---
    double bed_min_x{ 0.0 }, bed_min_y{ 0.0 }, bed_max_x{ 256.0 }, bed_max_y{ 256.0 };
    double margin{ 25.0 };             // kept clear on every bed edge [mm] (as the PA tests' bed-mesh area)
    double nozzle_diameter{ 0.4 };
    double line_width{ 0.42 };         // ruler line width [mm]
    double layer_height{ 0.2 };        // ruler line height = first layer height [mm]
    double filament_diameter{ 1.75 };
    double flow_ratio{ 1.0 };          // filament flow ratio x print flow ratio
    double max_volumetric_speed{ 0.0 };// > 0: probe flows are capped to it
};

enum class CalibPhase { Setup, Label, Reference, Ruler, Probe, Finish };

struct CalibOp
{
    enum class Type {
        Comment,   // text
        Geometry,  // width / height of the extrusions that follow (for the G-code viewer)
        TravelXY,  // x, y
        TravelZ,   // z (above the bed surface)
        Extrude,   // x, y, speed [mm/s], volume [mm^3 of filament]
        Retract,
        Unretract,
        Fan        // value = percent
    };
    Type        type{ Type::Comment };
    CalibPhase  phase{ CalibPhase::Setup };
    int         unit{ -1 };     // 0-based time unit of a Ruler extrusion, else -1
    double      x{ 0.0 }, y{ 0.0 }, z{ 0.0 };
    double      speed{ 0.0 };
    double      volume{ 0.0 };
    double      width{ 0.0 }, height{ 0.0 };
    int         value{ 0 };
    std::string text;
};

struct CalibPlan
{
    std::string error;            // non-empty: the test does not fit / bad input; ops is empty
    std::vector<CalibOp> ops;

    // What the ruler looks like (also echoed in the G-code CONFIG marker).
    int    units{ 0 };            // number of time units
    int    passes{ 1 };           // straight X passes per unit (1 = a single line)
    double line_length{ 0.0 };    // length of one X pass [mm]
    double unit_pitch{ 0.0 };     // Y distance from one unit's first pass to the next unit's [mm]
    double pass_spacing{ 0.0 };   // Y distance between the passes inside one unit [mm]
    double ruler_speed{ 0.0 };    // nozzle speed on the ruler [mm/s]
    double unit_time{ 0.0 };      // = line_time
    int    label_every{ 1 };      // a seconds label every this many units
    int    tick_every{ 1 };       // a tick mark every this many units
    int    marks{ 0 };            // in-line time marks drawn (mark_interval > 0)
    std::vector<double> probe_flows; // after capping

    // Footprint on the bed (bed coordinates) and totals.
    double min_x{ 0.0 }, min_y{ 0.0 }, max_x{ 0.0 }, max_y{ 0.0 };
    double ruler_z{ 0.0 }, witness_z{ 0.0 };
    double filament_area{ 2.405 };
    double extrusion_time{ 0.0 }; // s, sum of the extrusion moves (nominal, no acceleration)
    double volume{ 0.0 };         // mm^3 of filament
};

// PURE: lay the test out. On failure plan.error says why and what to change.
CalibPlan plan_calibration(const CalibParams &params);

struct CalibEmitOptions
{
    double      z_offset{ 0.0 };     // added to every Z
    int         nozzle_temperature{ 0 }; // > 0: set (no wait) before the test
    std::string height_tag;          // e.g. "HEIGHT:" / " LAYER_HEIGHT: " (without the ';')
    std::string width_tag;           // e.g. "WIDTH:"  / " LINE_WIDTH: "
};

// Turn the plan into G-code. Plan coordinates are bed coordinates; the writer's plate offset
// is taken into account. Every returned line ends in '\n'.
std::string emit_calibration_gcode(const CalibPlan &plan, GCodeWriter &writer, const CalibEmitOptions &options);

// Fill CalibParams from the full print config and the dialog's Calib_Params
// (start = flow, step = seconds per line, end = maximum seconds, thermal_dwell_* = the rest).
CalibParams make_calib_params(const DynamicPrintConfig &full_config, const Calib_Params &calib);

// --- results ---

// Safe seconds to store for a flow: `factor` (80 %) of the last clean time when a defect was
// seen; the full time when the whole ruler stayed clean (it is then a lower bound, STAGE4 §6).
double calibration_safe_seconds(double clean_seconds, bool defect_seen, double factor = 0.8);
// Insert or replace the (flow -> seconds) pair in a "q:t;q:t" table string and return the
// canonical spelling. Non-positive flow or seconds leaves the table unchanged.
std::string merge_calibration_entry(const std::string &table, double flow, double seconds);
// Parse "2, 4;8 12" into positive numbers (decimal point, any of , ; space as separator).
std::vector<double> parse_number_list(const std::string &text);

} // namespace ThermalDwell
} // namespace Slic3r

#endif // libslic3r_ThermalDwellCalib_hpp_
