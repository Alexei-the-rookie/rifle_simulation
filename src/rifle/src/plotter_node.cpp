#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <cairo/cairo.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <limits>
#include <string>
#include <vector>

class PlotterNode : public rclcpp::Node {
public:
    PlotterNode() : Node("plotter_node") {
        sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
            "/rifle/debug_state", 100,
            std::bind(&PlotterNode::callback, this, std::placeholders::_1));
        RCLCPP_INFO(this->get_logger(),
                    "Plotter Node Started. Recording data... Press Ctrl+C to stop and plot.");
    }

    void save_and_plot() {
        if (samples_.empty()) {
            RCLCPP_WARN(this->get_logger(), "No data recorded!");
            return;
        }
        RCLCPP_INFO(this->get_logger(), "Saving plots for %zu data points...",
                    samples_.size());

        save_csv();
        render_png();
    }

private:
    struct Sample {
        double t = 0.0;
        std::array<double, 10> state{};
        std::array<double, 4> u{};
        std::array<double, 6> tau{};
        std::array<double, 2> vleg{};
    };

    struct Series {
        std::string label;
        std::vector<double> y;
        double r = 0.12, g = 0.47, b = 0.71;
    };

    struct PlotSpec {
        int row = 0;
        int col = 0;
        std::string title;
        std::vector<Series> series;
        bool has_ylim = false;
        double ymin = 0.0;
        double ymax = 1.0;
        bool has_target = false;
        double target = 0.0;
    };

    void callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        if (msg->data.size() < 33) {
            return;
        }
        const double t = msg->data[0];
        if (!has_t0_) {
            t0_ = t;
            has_t0_ = true;
        }
        Sample s;
        s.t = t - t0_;
        for (int i = 0; i < 10; ++i) s.state[i] = msg->data[1 + i];
        for (int i = 0; i < 4; ++i) s.u[i] = msg->data[21 + i];
        for (int i = 0; i < 6; ++i) s.tau[i] = msg->data[25 + i];
        for (int i = 0; i < 2; ++i) s.vleg[i] = msg->data[31 + i];
        samples_.push_back(s);
    }

    void save_csv() {
        std::ofstream out("rifle_simulation_data.txt");
        if (!out) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open rifle_simulation_data.txt");
            return;
        }
        out << "# time, st_l_leg_ang, st_l_leg_ang_vel, st_r_leg_ang, st_r_leg_ang_vel, "
               "st_l_wheel_pos, st_l_wheel_vel, st_r_wheel_pos, st_r_wheel_vel, "
               "st_body_pitch, st_body_pitch_rate, "
               "u_l_virt_hip, u_r_virt_hip, u_l_wheel, u_r_wheel, "
               "tau_l_hip, tau_l_knee, tau_l_wheel, tau_r_hip, tau_r_knee, tau_r_wheel, "
               "vleg_l_len, vleg_r_len\n";
        out << std::fixed << std::setprecision(6);
        for (const auto &s : samples_) {
            out << s.t;
            for (double v : s.state) out << ',' << v;
            for (double v : s.u) out << ',' << v;
            for (double v : s.tau) out << ',' << v;
            for (double v : s.vleg) out << ',' << v;
            out << '\n';
        }
        out.close();
        RCLCPP_INFO(this->get_logger(), "Data saved successfully to rifle_simulation_data.txt");
    }

    void render_png() {
        constexpr int kWidth = 1500;
        constexpr int kHeight = 2500;
        cairo_surface_t *surface =
            cairo_image_surface_create(CAIRO_FORMAT_ARGB32, kWidth, kHeight);
        if (cairo_surface_status(surface) != CAIRO_STATUS_SUCCESS) {
            RCLCPP_ERROR(this->get_logger(), "Failed to create Cairo surface");
            cairo_surface_destroy(surface);
            return;
        }
        cairo_t *cr = cairo_create(surface);
        cairo_set_source_rgb(cr, 1.0, 1.0, 1.0);
        cairo_paint(cr);

        const auto blue = std::array<double, 3>{0.12, 0.47, 0.71};
        const auto orange = std::array<double, 3>{1.0, 0.50, 0.05};
        const auto green = std::array<double, 3>{0.17, 0.63, 0.17};

        auto idx = [this](auto getter) {
            std::vector<double> out;
            out.reserve(samples_.size());
            for (const auto &s : samples_) out.push_back(getter(s));
            return out;
        };

        std::vector<PlotSpec> plots;
        auto add_plot = [&](int row, int col, const std::string &title) -> PlotSpec & {
            plots.emplace_back();
            plots.back().row = row;
            plots.back().col = col;
            plots.back().title = title;
            return plots.back();
        };
        auto add_series = [&](PlotSpec &p, const std::string &label,
                              std::vector<double> y, const std::array<double, 3> &c) {
            Series s;
            s.label = label;
            s.y = std::move(y);
            s.r = c[0];
            s.g = c[1];
            s.b = c[2];
            p.series.push_back(std::move(s));
        };

        {
            auto &p = add_plot(0, 0, "Body Pitch");
            add_series(p, "Pitch (rad)", idx([](const Sample &s) { return s.state[8]; }), blue);
            p.has_ylim = true; p.ymin = -1.5; p.ymax = 1.5;
        }
        {
            auto &p = add_plot(0, 1, "Body Pitch Rate");
            add_series(p, "Pitch Rate (rad/s)", idx([](const Sample &s) { return s.state[9]; }), orange);
            p.has_ylim = true; p.ymin = -10.0; p.ymax = 10.0;
        }
        {
            auto &p = add_plot(1, 0, "Virtual Leg Angles");
            add_series(p, "L Leg Angle", idx([](const Sample &s) { return s.state[0]; }), blue);
            add_series(p, "R Leg Angle", idx([](const Sample &s) { return s.state[2]; }), orange);
        }
        {
            auto &p = add_plot(1, 1, "LQR Output: Wheel Torques");
            add_series(p, "L Wheel Torque (u)", idx([](const Sample &s) { return s.u[2]; }), blue);
            add_series(p, "R Wheel Torque (u)", idx([](const Sample &s) { return s.u[3]; }), orange);
            p.has_ylim = true; p.ymin = -100.0; p.ymax = 100.0;
        }
        {
            auto &p = add_plot(2, 0, "LQR Output: Virtual Hip Torques");
            add_series(p, "L Leg Virtual Torque", idx([](const Sample &s) { return s.u[0]; }), blue);
            add_series(p, "R Leg Virtual Torque", idx([](const Sample &s) { return s.u[1]; }), orange);
            p.has_ylim = true; p.ymin = -100.0; p.ymax = 100.0;
        }
        {
            auto &p = add_plot(2, 1, "Virtual Leg Lengths");
            add_series(p, "L Leg Length", idx([](const Sample &s) { return s.vleg[0]; }), blue);
            add_series(p, "R Leg Length", idx([](const Sample &s) { return s.vleg[1]; }), orange);
            p.has_target = true;
            p.target = 0.176;
        }
        {
            auto &p = add_plot(3, 0, "Wheel Velocities");
            add_series(p, "L Wheel Vel", idx([](const Sample &s) { return s.state[5]; }), blue);
            add_series(p, "R Wheel Vel", idx([](const Sample &s) { return s.state[7]; }), orange);
        }
        {
            auto &p = add_plot(3, 1, "Actual Hip Torques");
            add_series(p, "L Hip Torque", idx([](const Sample &s) { return s.tau[0]; }), blue);
            add_series(p, "R Hip Torque", idx([](const Sample &s) { return s.tau[3]; }), orange);
        }
        {
            auto &p = add_plot(4, 0, "Actual Knee Torques");
            add_series(p, "L Knee Torque", idx([](const Sample &s) { return s.tau[1]; }), blue);
            add_series(p, "R Knee Torque", idx([](const Sample &s) { return s.tau[4]; }), orange);
        }
        (void)green;

        for (const auto &p : plots) {
            draw_plot(cr, p);
        }

        cairo_destroy(cr);
        const cairo_status_t status =
            cairo_surface_write_to_png(surface, "rifle_simulation_plot.png");
        cairo_surface_destroy(surface);
        if (status != CAIRO_STATUS_SUCCESS) {
            RCLCPP_ERROR(this->get_logger(), "Plot save failed: %s",
                         cairo_status_to_string(status));
        } else {
            RCLCPP_INFO(this->get_logger(), "Plot saved to rifle_simulation_plot.png");
        }
    }

    static void draw_text(cairo_t *cr, double x, double y, const std::string &text,
                          double size, bool bold = false) {
        cairo_select_font_face(cr, "DejaVu Sans", CAIRO_FONT_SLANT_NORMAL,
                               bold ? CAIRO_FONT_WEIGHT_BOLD : CAIRO_FONT_WEIGHT_NORMAL);
        cairo_set_font_size(cr, size);
        cairo_move_to(cr, x, y);
        cairo_show_text(cr, text.c_str());
    }

    void draw_plot(cairo_t *cr, const PlotSpec &p) const {
        constexpr double cell_w = 750.0;
        constexpr double cell_h = 500.0;
        const double x0 = p.col * cell_w;
        const double y0 = p.row * cell_h;
        const double left = x0 + 85.0;
        const double right = x0 + cell_w - 35.0;
        const double top = y0 + 55.0;
        const double bottom = y0 + cell_h - 65.0;
        const double plot_w = right - left;
        const double plot_h = bottom - top;

        // Title
        cairo_set_source_rgb(cr, 0.0, 0.0, 0.0);
        cairo_text_extents_t ext;
        cairo_select_font_face(cr, "DejaVu Sans", CAIRO_FONT_SLANT_NORMAL,
                               CAIRO_FONT_WEIGHT_BOLD);
        cairo_set_font_size(cr, 19.0);
        cairo_text_extents(cr, p.title.c_str(), &ext);
        cairo_move_to(cr, left + (plot_w - ext.width) / 2.0, y0 + 34.0);
        cairo_show_text(cr, p.title.c_str());

        if (samples_.empty() || p.series.empty() || p.series[0].y.empty()) {
            return;
        }

        const double t_min = samples_.front().t;
        const double t_max = samples_.back().t;
        const double t_span = (t_max > t_min) ? (t_max - t_min) : 1.0;

        double y_min = std::numeric_limits<double>::infinity();
        double y_max = -std::numeric_limits<double>::infinity();
        if (p.has_ylim) {
            y_min = p.ymin;
            y_max = p.ymax;
        } else {
            for (const auto &s : p.series) {
                for (double v : s.y) {
                    if (std::isfinite(v)) {
                        y_min = std::min(y_min, v);
                        y_max = std::max(y_max, v);
                    }
                }
            }
            if (p.has_target) {
                y_min = std::min(y_min, p.target);
                y_max = std::max(y_max, p.target);
            }
            if (!std::isfinite(y_min) || !std::isfinite(y_max)) {
                y_min = -1.0;
                y_max = 1.0;
            }
            if (y_max - y_min < 1e-9) {
                y_min -= 1.0;
                y_max += 1.0;
            } else {
                const double pad = 0.08 * (y_max - y_min);
                y_min -= pad;
                y_max += pad;
            }
        }
        const double y_span = y_max - y_min;

        auto map_x = [&](double t) {
            return left + (t - t_min) / t_span * plot_w;
        };
        auto map_y = [&](double v) {
            return bottom - (v - y_min) / y_span * plot_h;
        };

        // Grid
        cairo_set_line_width(cr, 1.0);
        cairo_set_source_rgb(cr, 0.88, 0.88, 0.88);
        for (int i = 0; i <= 5; ++i) {
            const double gx = left + plot_w * i / 5.0;
            cairo_move_to(cr, gx, top);
            cairo_line_to(cr, gx, bottom);
            const double gy = bottom - plot_h * i / 5.0;
            cairo_move_to(cr, left, gy);
            cairo_line_to(cr, right, gy);
        }
        cairo_stroke(cr);

        // Axes
        cairo_set_source_rgb(cr, 0.0, 0.0, 0.0);
        cairo_set_line_width(cr, 1.2);
        cairo_rectangle(cr, left, top, plot_w, plot_h);
        cairo_stroke(cr);

        // Tick labels
        const int y_decimals = (y_span < 0.02) ? 4 : ((y_span < 1.0) ? 3 : 2);
        for (int i = 0; i <= 5; ++i) {
            const double frac = i / 5.0;
            const double t_val = t_min + t_span * frac;
            char label[64];
            snprintf(label, sizeof(label), "%.2f", t_val);
            cairo_set_source_rgb(cr, 0.1, 0.1, 0.1);
            cairo_text_extents(cr, label, &ext);
            const double gx = left + plot_w * frac;
            cairo_move_to(cr, gx - ext.width / 2.0, bottom + 22.0);
            cairo_show_text(cr, label);

            const double y_val = y_min + y_span * frac;
            snprintf(label, sizeof(label), "%.*f", y_decimals, y_val);
            cairo_text_extents(cr, label, &ext);
            const double gy = bottom - plot_h * frac;
            cairo_move_to(cr, left - 10.0 - ext.width, gy + 4.0);
            cairo_show_text(cr, label);
        }

        // Series lines
        for (const auto &s : p.series) {
            cairo_set_source_rgb(cr, s.r, s.g, s.b);
            cairo_set_line_width(cr, 1.6);
            cairo_set_dash(cr, nullptr, 0, 0.0);
            bool started = false;
            for (size_t i = 0; i < s.y.size(); ++i) {
                if (!std::isfinite(s.y[i])) continue;
                const double px = map_x(samples_[i].t);
                const double py = map_y(s.y[i]);
                if (!started) {
                    cairo_move_to(cr, px, py);
                    started = true;
                } else {
                    cairo_line_to(cr, px, py);
                }
            }
            cairo_stroke(cr);
        }

        // Target line
        if (p.has_target) {
            cairo_set_source_rgb(cr, 0.84, 0.15, 0.16);
            cairo_set_line_width(cr, 1.4);
            const double dash[2] = {8.0, 6.0};
            cairo_set_dash(cr, dash, 2, 0.0);
            const double py = map_y(p.target);
            cairo_move_to(cr, left, py);
            cairo_line_to(cr, right, py);
            cairo_stroke(cr);
            cairo_set_dash(cr, nullptr, 0, 0.0);
        }

        // Legend
        size_t legend_count = p.series.size() + (p.has_target ? 1 : 0);
        const double legend_w = 235.0;
        const double legend_h = 14.0 + legend_count * 18.0;
        const double lx = left + 10.0;
        const double ly = top + 10.0;
        cairo_set_source_rgba(cr, 1.0, 1.0, 1.0, 0.85);
        cairo_rectangle(cr, lx, ly, legend_w, legend_h);
        cairo_fill(cr);
        cairo_set_source_rgb(cr, 0.8, 0.8, 0.8);
        cairo_set_line_width(cr, 0.8);
        cairo_rectangle(cr, lx, ly, legend_w, legend_h);
        cairo_stroke(cr);

        double entry_y = ly + 16.0;
        for (const auto &s : p.series) {
            cairo_set_source_rgb(cr, s.r, s.g, s.b);
            cairo_set_line_width(cr, 2.0);
            cairo_move_to(cr, lx + 8.0, entry_y - 4.0);
            cairo_line_to(cr, lx + 34.0, entry_y - 4.0);
            cairo_stroke(cr);
            cairo_set_source_rgb(cr, 0.0, 0.0, 0.0);
            draw_text(cr, lx + 40.0, entry_y, s.label, 11.0);
            entry_y += 18.0;
        }
        if (p.has_target) {
            cairo_set_source_rgb(cr, 0.84, 0.15, 0.16);
            cairo_set_line_width(cr, 2.0);
            const double dash[2] = {6.0, 4.0};
            cairo_set_dash(cr, dash, 2, 0.0);
            cairo_move_to(cr, lx + 8.0, entry_y - 4.0);
            cairo_line_to(cr, lx + 34.0, entry_y - 4.0);
            cairo_stroke(cr);
            cairo_set_dash(cr, nullptr, 0, 0.0);
            cairo_set_source_rgb(cr, 0.0, 0.0, 0.0);
            draw_text(cr, lx + 40.0, entry_y, "Target", 11.0);
        }
    }

    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_;
    std::vector<Sample> samples_;
    double t0_ = 0.0;
    bool has_t0_ = false;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PlotterNode>();
    rclcpp::spin(node);
    node->save_and_plot();
    rclcpp::shutdown();
    return 0;
}
