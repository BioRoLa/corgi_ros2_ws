#include <iostream>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <fstream>
#include <vector>
#include <array>
#include <Eigen/Dense>
#include <string>
#include <limits>
#include "corgi_utils/leg_model.hpp"
#include "corgi_utils/fitted_coefficient.hpp"

LegModel::LegModel(bool sim) : 
    /* Initializer List */
    max_theta(M_PI * 160.0 / 180.0),
    min_theta(M_PI * 16.9 / 180.0), // 17.0, set 16.9 to alllow floating point error
    theta0(M_PI * 17.0 / 180.0),
    beta0(M_PI * 90.0 / 180.0),
    // Wheel radius
    R(0.1), // 10 cm
    r(sim? 0.019 : 0.019), // No tire 0.0125: With tire 0.019// they are now the same in webots
    radius(R + r),
    // Foot design parameters
    foot_offset(0.03),         // 30 mm
    tyre_thickness(0.015),     // 15 mm
    foot_radius(R + foot_offset + tyre_thickness),
    tread_radius(R + foot_offset),
    wheel_thickness(0.04),
    tread_half_width(wheel_thickness / 2.0 - tyre_thickness),
    abad_axis_to_wheel_plane(0.091675),
    d_wheel(abad_axis_to_wheel_plane),
    contact_radius(foot_radius),
    // Linkage parameters
    arc_HF(M_PI * 130.0 / 180.0),
    arc_BC(M_PI * 101.0 / 180.0),
    l1(0.8 * R),
    l2(R - l1),
    l3(2.0 * R * sin(arc_BC / 2.0)),
    l4(0.882966335 * R),
    l5(0.9 * R),
    l6(0.4 * R),
    l7(2.0 * R * sin((arc_HF - arc_BC - theta0) / 2.0)),
    l8(2.0 * R * sin((M_PI - arc_HF) / 2.0)),
    // Useful parameters
    l_AE(l5 + l6),
    l_BF(2.0 * R * sin((arc_HF - theta0) / 2.0)),
    l_BH(2.0 * R * sin(theta0 / 2.0)),
    ang_UBC((M_PI - arc_BC) / 2.0),
    ang_LFG((M_PI - (M_PI - arc_HF)) / 2.0),
    ang_BCF(std::acos((l3*l3 + l7*l7 - l_BF*l_BF) / (2.0*l3*l7)))
{
    // Initialize positions
    this->forward(theta0, 0.0);
}//end LegModel

namespace {
// Rate-limited stderr note: at most one line per second per site, carrying
// how many were suppressed. Static state is fine here -- this exists to stop
// a hot path from blocking on a pipe, not to be a general logger.
struct ClampNote {
    long long n = 0;
    std::chrono::steady_clock::time_point last;
    // The offending values, not just how many there were. A count says the
    // clamp fired; the VALUE says why. 0.0 means a module's state was never
    // populated; ~94 means a degrees value reached a radians argument
    // (94.7 deg = 1.653 rad, and 94.7 rad is far outside max_theta);
    // anything else means genuine garbage. Measured 2026-09-01: 3 of 4 legs
    // clamp on every tick and nobody knew which values were arriving.
    double lo_val = 0.0;   // smallest offender this window
    double hi_val = 0.0;   // largest offender this window
    bool seen = false;
};
ClampNote clamp_hi_, clamp_lo_;

void note_clamp(ClampNote& c, const char* msg, double offending) {
    ++c.n;
    if (!c.seen) { c.lo_val = c.hi_val = offending; c.seen = true; }
    if (offending < c.lo_val) c.lo_val = offending;
    if (offending > c.hi_val) c.hi_val = offending;
    auto now = std::chrono::steady_clock::now();
    if (now - c.last < std::chrono::seconds(1)) return;
    c.last = now;
    std::cerr << msg << "  (" << c.n << " since last report; offending theta "
              << c.lo_val << " to " << c.hi_val << " rad = "
              << (c.lo_val * 180.0 / M_PI) << " to "
              << (c.hi_val * 180.0 / M_PI) << " deg)\n";
    c.n = 0;
    c.seen = false;
}
}  // namespace

void LegModel::forward(double theta_in, double beta_in, bool vector) {
    theta = theta_in;
    beta = beta_in;

    // Limit theta.
    //
    // These used to print on every clamp. forward() is called once per leg
    // per tick by force_control and twice per leg per tick by
    // force_estimation -- up to ~12,000 lines/s across three nodes, all
    // through one `ros2 launch` pipe reader that prefixes every line. When
    // that reader falls behind the write() BLOCKS the 1 kHz control thread,
    // which is a kernel wait, not a scheduling decision: SCHED_FIFO cannot
    // help a thread that is not asking for CPU. See log S313 / S318.5.
    //
    // Still reported, but rate-limited to once a second per direction and
    // with a count, so a persistent clamp is visible without being a
    // denial-of-service on its own control loop.
    if (theta > max_theta) {
        theta = max_theta;
        note_clamp(clamp_hi_, "Theta exceeds upper limit. Set to max_theta.", theta_in);
    }
    if (theta < min_theta) {
        theta = min_theta;
        note_clamp(clamp_lo_, "Theta below lower limit. Set to min_theta.", theta_in);
    }

    // Calculate positions
    this->calculate();
    this->rotate();
    if (vector) {
        this->to_vector();
    }
}

void LegModel::calculate() {
    using namespace std::complex_literals; // For 1i
    // Forward kinematics calculations
    A_l_c = l1 * std::exp(1i * theta);
    B_l_c = R * std::exp(1i * theta);
    ang_OEA = std::asin(std::abs(A_l_c.imag()) / l_AE);
    E_c = A_l_c.real() - l_AE * cos(ang_OEA);
    D_l_c = E_c + l6 * std::exp(1i * ang_OEA);
    l_BD = std::abs(D_l_c - B_l_c);
    ang_DBC = std::acos((l_BD * l_BD + l3 * l3 - l4 * l4) / (2.0 * l_BD * l3));
    C_l_c = B_l_c + (D_l_c - B_l_c) * std::exp(-1i * ang_DBC) * (l3 / l_BD);
    F_l_c = C_l_c + (B_l_c - C_l_c) * std::exp(-1i * ang_BCF) * (l7 / l3);
    ang_OGF = std::asin(std::abs(F_l_c.imag()) / l8);
    G_c = F_l_c.real() - l8 * cos(ang_OGF);
    U_l_c = B_l_c + (C_l_c - B_l_c) * std::exp(1i * ang_UBC) * (R / l3);
    L_l_c = F_l_c + (G_c - F_l_c) * std::exp(1i * ang_LFG) * (R / l8);
    H_l_c = U_l_c + (B_l_c - U_l_c) * std::exp(-1i * theta0);
    
    // Foot characteristics
    O_r_c = G_c.real() + R;
    I_l_c = O_r_c + (R + foot_offset) * std::exp(1i * (M_PI * 140.0 / 180.0));
    ang_OC = std::arg(C_l_c);
    J_l_c = U_l_c + (R + foot_offset) * std::exp(1i * (M_PI * 140.0 / 180.0 + std::arg(H_l_c - U_l_c)));
    H_extend_l_c = U_l_c + (R + foot_offset) * std::exp(1i * std::arg(H_l_c - U_l_c));
    
    this->symmetry();
}

void LegModel::symmetry() {
    // Symmetric positions
    A_r_c = std::conj(A_l_c);
    B_r_c = std::conj(B_l_c);
    C_r_c = std::conj(C_l_c);
    D_r_c = std::conj(D_l_c);
    F_r_c = std::conj(F_l_c);
    H_r_c = std::conj(H_l_c);
    U_r_c = std::conj(U_l_c);
    L_r_c = std::conj(L_l_c);
    
    // Foot characteristics symmetry
    I_r_c = std::conj(I_l_c);
    J_r_c = std::conj(J_l_c);
    H_extend_r_c = std::conj(H_extend_l_c);
}

void LegModel::rotate() {
    using namespace std::complex_literals;
    std::complex<double> rot_ang = std::exp(1i * (beta + beta0));
    // Rotate positions
    A_l_c *= rot_ang;
    A_r_c *= rot_ang;
    B_l_c *= rot_ang;
    B_r_c *= rot_ang;
    C_l_c *= rot_ang;
    C_r_c *= rot_ang;
    D_l_c *= rot_ang;
    D_r_c *= rot_ang;
    E_c   *= rot_ang;
    F_l_c *= rot_ang;
    F_r_c *= rot_ang;
    G_c   *= rot_ang;
    H_l_c *= rot_ang;
    H_r_c *= rot_ang;
    U_l_c *= rot_ang;
    U_r_c *= rot_ang;
    L_l_c *= rot_ang;
    L_r_c *= rot_ang;
    
    // Rotate foot characteristics
    O_r_c *= rot_ang;
    I_l_c *= rot_ang;
    I_r_c *= rot_ang;
    J_l_c *= rot_ang;
    J_r_c *= rot_ang;
    H_extend_l_c *= rot_ang;
    H_extend_r_c *= rot_ang;
}

void LegModel::to_vector() {
    A_l = {A_l_c.real(), A_l_c.imag()};
    A_r = {A_r_c.real(), A_r_c.imag()};
    B_l = {B_l_c.real(), B_l_c.imag()};
    B_r = {B_r_c.real(), B_r_c.imag()};
    C_l = {C_l_c.real(), C_l_c.imag()};
    C_r = {C_r_c.real(), C_r_c.imag()};
    D_l = {D_l_c.real(), D_l_c.imag()};
    D_r = {D_r_c.real(), D_r_c.imag()};
    E   = {E_c.real()  , E_c.imag()};
    F_l = {F_l_c.real(), F_l_c.imag()};
    F_r = {F_r_c.real(), F_r_c.imag()};
    G   = {G_c.real()  , G_c.imag()};
    H_l = {H_l_c.real(), H_l_c.imag()};
    H_r = {H_r_c.real(), H_r_c.imag()};
    U_l = {U_l_c.real(), U_l_c.imag()};
    U_r = {U_r_c.real(), U_r_c.imag()};
    L_l = {L_l_c.real(), L_l_c.imag()};
    L_r = {L_r_c.real(), L_r_c.imag()};
    
    // Foot characteristics
    O_r = {O_r_c.real(), O_r_c.imag()};
    I_l = {I_l_c.real(), I_l_c.imag()};
    I_r = {I_r_c.real(), I_r_c.imag()};
    J_l = {J_l_c.real(), J_l_c.imag()};
    J_r = {J_r_c.real(), J_r_c.imag()};
    H_extend_l = {H_extend_l_c.real(), H_extend_l_c.imag()};
    H_extend_r = {H_extend_r_c.real(), H_extend_r_c.imag()};
}

std::array<std::array<double, 2>, 2> LegModel::rot(double ang) {
    // Returns 2D rotation matrix for given angle.
    double cos_ang = std::cos(ang);
    double sin_ang = std::sin(ang);
    return {{{cos_ang, -sin_ang}, {sin_ang, cos_ang}}};
}

std::array<double, 2> LegModel::rim_point(double alpha) {
    return this->rim_point(alpha, 0);
}

double LegModel::rim_radius(double w) const {
    // Flat tread for |w| <= tread_half_width, then a corner fillet of radius
    // tyre_thickness down to tread_radius at the wheel edge.
    double excess = std::abs(w) - tread_half_width;
    if (excess <= 0.0) return foot_radius;
    return tread_radius + std::sqrt(std::max(0.0, tyre_thickness * tyre_thickness - excess * excess));
}

std::array<double, 3> LegModel::rim_point_3d(double alpha, int rim_in, double w, double gamma_in) {
    std::array<double, 2> p = this->rim_point(alpha, rim_in, w);
    double lateral = abad_axis_to_wheel_plane + w;
    double sin_g = std::sin(gamma_in);
    double cos_g = std::cos(gamma_in);
    return {p[0], lateral * cos_g - p[1] * sin_g, lateral * sin_g + p[1] * cos_g};
}

std::array<double, 2> LegModel::rim_point(double alpha, int rim_in, double w) {
    // Calculates point on the wheel rim for given alpha angle (degrees).
    // Alpha is the material parameter: foot [-40,40], right upper [40,180],
    // left upper [-180,-40]. It is not a world-frame bearing.
    
    this->forward(theta, beta, true);
    double a_mod = std::remainder(alpha, 360.0);
    double alpha_rad = a_mod * M_PI / 180.0;
    
    // Select rim segment and center point
    std::array<double, 2> center;
    std::array<double, 2> direction_point;
    double angle = 0.0;
    
    if (rim_in == 0) {
        rim_in = (a_mod >= -40.0 && a_mod <= 40.0) ? 1 : (a_mod > 40.0 ? 2 : 3);
    }

    if (rim_in == 1) {
        // Foot rim
        center = O_r;
        direction_point = G;
        angle = alpha_rad;
    } else if (rim_in == 2) {
        // Upper rim RHS
        center = U_r;
        direction_point = J_r;
        angle = (a_mod - 40.0) * M_PI / 180.0;
    } else if (rim_in == 3) {
        // Upper rim LHS
        center = U_l;
        direction_point = J_l;
        angle = (a_mod + 40.0) * M_PI / 180.0;
    } else {
        throw std::invalid_argument("3D rim must be 1 (foot), 2 (right upper), or 3 (left upper).");
    }
    
    // Compute unit direction vector
    double dx = direction_point[0] - center[0];
    double dy = direction_point[1] - center[1];
    double norm = std::sqrt(dx*dx + dy*dy);
    norm = (norm < 1e-10) ? 1.0 : norm;
    dx /= norm;
    dy /= norm;
    
    // Apply rotation
    auto rot_mat = rot(angle);
    double rotated_x = rot_mat[0][0] * dx + rot_mat[0][1] * dy;
    double rotated_y = rot_mat[1][0] * dx + rot_mat[1][1] * dy;
    
    double r_eff = this->rim_radius(w);
    return {{center[0] + r_eff * rotated_x, center[1] + r_eff * rotated_y}};
}
// TODO: remove contact_map after contact_map_3d is fully tested and validated in simulation　
void LegModel::contact_map(double theta_in, double beta_in, double slope, bool contact_upper, bool contact_lower) {
        using namespace std::complex_literals;
        double beta_adjusted = beta_in - slope;

        this->forward(theta_in, beta_adjusted, false);

        std::complex<double> LG_l = (G_c - L_l_c) / R * radius + L_l_c;     // L_l -> G -> rim point
        std::complex<double> LG_r = (G_c - L_r_c) / R * radius + L_r_c;     // L_r -> G -> rim point
        std::complex<double> UH_l = (H_l_c - U_l_c) / R * radius + U_l_c;   // U_l -> H_l -> rim point
        std::complex<double> UH_r = (H_r_c - U_r_c) / R * radius + U_r_c;   // U_r -> H_r -> rim point
        std::complex<double> LF_l = (F_l_c - L_l_c) / R * radius + L_l_c;   // L_l -> F_l -> rim point
        std::complex<double> LF_r = (F_r_c - L_r_c) / R * radius + L_r_c;   // L_r -> F_r -> rim point
        std::complex<double> UF_l = (F_l_c - U_l_c) / R * radius + U_l_c;   // U_l -> F_l -> rim point
        std::complex<double> UF_r = (F_r_c - U_r_c) / R * radius + U_r_c;   // U_r -> F_r -> rim point

        std::array<std::array<double, 3>, 6> arc_list = {
            this->arc_min(UH_l, UF_l, U_l_c, "left upper"),
            this->arc_min(LF_l, LG_l, L_l_c, "left lower"),
            this->arc_min(LG_l, LG_r, G_c, "G"),
            this->arc_min(LG_r, LF_r, L_r_c, "right lower"),
            this->arc_min(UF_r, UH_r, U_r_c, "right upper"),
            {0.0, 0.0, 0.0}
        };
        if (!contact_upper) {
            arc_list[0][0] = 1.0;
            arc_list[4][0] = 1.0;
        }//end if
        if (!contact_lower) {
            arc_list[1][0] = 1.0;
            arc_list[3][0] = 1.0;
        }//end if 
        
        double min_value = arc_list[0][0];
        int min_index = 0;
        for(int i=1; i<6; i++){
            if (arc_list[i][0] < min_value) {
                min_value = arc_list[i][0];
                min_index = i;
            }//end if
        }//end for

        rim = min_index==5? 0 : min_index+1;
        alpha = arc_list[min_index][1];
        contact_p = {arc_list[min_index][2], arc_list[min_index][0]};
        if (slope != 0.0) {
            double x_new = contact_p[0]*cos(slope) - contact_p[1]*sin(slope);
            double y_new = contact_p[0]*sin(slope) + contact_p[1]*cos(slope);
            contact_p = {x_new, y_new};
        }//end if
}//end contact_mapcontact_map_3d
void LegModel::contact_map_3d(double theta_in, double beta_in, double gamma_in, double slope, bool contact_upper, bool contact_lower) {
    // As in contact_map(), slope describes ground inclination in the x-z plane.
    this->contact_map_3d(theta_in, beta_in, gamma_in,
                        std::array<double, 3>{-std::sin(slope), 0.0, std::cos(slope)},
                        contact_upper, contact_lower);
}

void LegModel::contact_map_3d(double theta_in, double beta_in, double gamma_in, const std::array<double, 3>& ground_normal, bool contact_upper, bool contact_lower) {
    using namespace std::complex_literals;
    double normal_norm = std::hypot(std::hypot(ground_normal[0], ground_normal[1]), ground_normal[2]);
    if (!std::isfinite(normal_norm) || normal_norm == 0.0) {
        throw std::invalid_argument("Ground normal must be finite and nonzero.");
    }

    gamma = gamma_in;
    double sin_g = std::sin(gamma);
    double cos_g = std::cos(gamma);

    // Project the ground normal into the wheel frame: R_x(gamma)^T * normal.
    double normal_x = ground_normal[0] / normal_norm;
    double normal_y = (ground_normal[1] * cos_g + ground_normal[2] * sin_g) / normal_norm;
    double normal_z = (-ground_normal[1] * sin_g + ground_normal[2] * cos_g) / normal_norm;
    double normal_plane = std::hypot(normal_x, normal_z);
    double slope_adjusted = normal_plane > 1e-12 ? std::atan2(-normal_x, normal_z) : 0.0;
    double beta_adjusted = beta_in - slope_adjusted;

    // Work in a ground-aligned 2D frame, following contact_map() on dev.
    this->forward(theta_in, beta_adjusted, false);
    double scaled_radius = foot_radius / (R + foot_offset);
    std::complex<double> OI_l = (I_l_c - O_r_c) * scaled_radius + O_r_c;
    std::complex<double> OI_r = (I_r_c - O_r_c) * scaled_radius + O_r_c;
    std::complex<double> UJ_r = (J_r_c - U_r_c) * scaled_radius + U_r_c;
    std::complex<double> UH_r = (H_extend_r_c - U_r_c) * scaled_radius + U_r_c;
    std::complex<double> UH_l = (H_extend_l_c - U_l_c) * scaled_radius + U_l_c;
    std::complex<double> UJ_l = (J_l_c - U_l_c) * scaled_radius + U_l_c;

    // Each result is {lowest height, alpha in radians, contact x}, as on dev.
    // The last entry represents no enabled rim; it must not clip positive heights.
    double no_contact = std::numeric_limits<double>::infinity();
    std::array<std::array<double, 3>, 4> arc_list = {
        this->arc_min_3d(OI_l, OI_r, O_r_c, "foot"),
        this->arc_min_3d(UJ_r, UH_r, U_r_c, "right upper"),
        this->arc_min_3d(UH_l, UJ_l, U_l_c, "left upper"),
        {no_contact, 0.0, 0.0}
    };
    if (!contact_upper) {
        arc_list[1][0] = no_contact;
        arc_list[2][0] = no_contact;
    }
    if (!contact_lower) {
        arc_list[0][0] = no_contact;
    }

    // The tyre is a torus: a flat tread of half width tread_half_width with
    // corner fillets of radius tyre_thickness. For each rim arc, e_r is the
    // in-plane radial direction of its lowest point; the cross-section point
    // furthest along -normal is the support point of the fillet on the low side.
    const std::array<std::complex<double>, 3> centers = {O_r_c, U_r_c, U_l_c};
    bool tilted = std::abs(normal_y) > 1e-4;  // near upright: tread centre

    double min_value = no_contact;
    int min_index = 3;
    double min_w = 0.0;
    double min_radius = foot_radius;
    std::complex<double> min_point = 0.0;
    for (int i = 0; i < 3; i++) {
        if (!std::isfinite(arc_list[i][0])) continue;
        std::complex<double> e_r = (std::complex<double>(arc_list[i][2], arc_list[i][0]) - centers[i]) / foot_radius;
        double w = 0.0;
        double rho = foot_radius;
        if (tilted) {
            double radial = std::max(0.0, -normal_plane * e_r.imag());
            double norm = std::hypot(radial, normal_y);
            rho = tread_radius + tyre_thickness * radial / norm;
            w = -std::copysign(tread_half_width, normal_y) - tyre_thickness * normal_y / norm;
        }
        std::complex<double> point = centers[i] + rho * e_r;
        double height = normal_plane * point.imag() + normal_y * (abad_axis_to_wheel_plane + w);
        if (height < min_value) {
            min_value = height;
            min_index = i;
            min_w = w;
            min_radius = rho;
            min_point = point;
        }
    }

    rim = min_index == 3 ? 0 : min_index + 1;
    alpha = arc_list[min_index][1] * 180.0 / M_PI;
    contact_w = min_w;
    contact_radius = min_radius;
    d_wheel = abad_axis_to_wheel_plane + contact_w;
    contact_p = {0.0, 0.0};
    contact_p_3d = {0.0, 0.0, 0.0};
    if (rim != 0) {
        std::complex<double> contact = min_point * std::exp(1i * slope_adjusted);
        contact_p = {contact.real(), contact.imag()};
        contact_p_3d = {contact_p[0],
                        d_wheel * cos_g - contact_p[1] * sin_g,
                        d_wheel * sin_g + contact_p[1] * cos_g};
    }

    // Leave joint positions and beta in the input frame, not the search frame.
    this->forward(theta_in, beta_in, true);
}//end contact_map_3d

std::array<double, 3> LegModel::arc_min_3d(const std::complex<double>& p1, const std::complex<double>& p2, const std::complex<double>& O, const std::string& rim) {
    using namespace std::complex_literals;
    double lowest_point = 0.0;
    double alpha = 0.0;
    double contact_x = 0.0;
    double bias_alpha = 0.0;
    if (rim == "foot") {
        bias_alpha = -40.0 * M_PI / 180.0;
    } else if (rim == "right upper") {
        bias_alpha = 40.0 * M_PI / 180.0;
    } else if (rim == "left upper") {
        bias_alpha = -M_PI;
    }

    // All three arcs run counterclockwise from p1 to p2, including wraparound.
    double arc_angle = std::arg((p2 - O) / (p1 - O));
    if (arc_angle < 0.0) arc_angle += 2.0 * M_PI;
    double down_angle = std::arg(-1i / (p1 - O));
    if (down_angle < 0.0) down_angle += 2.0 * M_PI;
    double cal_err = 1e-12;
    if (2.0 * M_PI - down_angle < cal_err) down_angle = 0.0;
    bool in_range = down_angle <= arc_angle + cal_err;

    if (in_range) {
        lowest_point = O.imag() - foot_radius;
        alpha = std::min(down_angle, arc_angle);
        contact_x = O.real();
    } else {
        // A finite arc can also touch at an endpoint; keep its actual height.
        bool first_lower = p1.imag() <= p2.imag();
        std::complex<double> smaller = first_lower ? p1 : p2;
        lowest_point = smaller.imag();
        alpha = first_lower ? 0.0 : arc_angle;
        contact_x = smaller.real();
    }

    return {lowest_point, alpha + bias_alpha, contact_x};
}//end arc_min_3d

std::array<double, 3> LegModel::arc_min(const std::complex<double>& p1, const std::complex<double>& p2, const std::complex<double>& O, const std::string& rim) {
        using namespace std::complex_literals;
        double lowest_point = 0.0;
        double alpha = 0.0;
        double contact_x = 0.0;
        double bias_alpha = 0.0;

        if (rim == "left upper") {
            bias_alpha = -M_PI;
        } else if (rim == "left lower") {
            bias_alpha = -M_PI / 3.6; // -50 degrees
        } else if (rim == "G") {
            // std::complex<double> direction_G = p1 + p2;
            // bias_alpha = std::arg((p1 - O) / (p2 - O));
            bias_alpha = 0.0;
        } else if (rim == "right lower") {
            bias_alpha = 0.0;
        } else if (rim == "right upper") {
            bias_alpha = M_PI / 3.6; // 50 degrees
        }//end if else

        double cal_err = 1e-4;
        bool in_range = ((p2 - O).real() >= -cal_err) && ((p1 - O).real() <= cal_err);

        if (in_range) {
            if (rim == "G") {
                lowest_point = O.imag() - r;
            } else {
                lowest_point = O.imag() - radius;
            }//end if else
            alpha = std::arg(-1i / (p1 - O));
            contact_x = O.real();
        } else {
            std::complex<double> smaller = (p1.imag() < p2.imag()) ? p1 : p2;
            lowest_point = 1.0; // Set to a large value if not normal contact
            alpha = std::arg((smaller - O) / (p1 - O));
            contact_x = 0.0;  // set to 0 if not normal contact
        }//end if else

        return {lowest_point, alpha + bias_alpha, contact_x};
}//end arc_min

// Note: The inverse and move functions require root-finding and numerical methods that are complex to implement.
// For a complete implementation, you would need to use numerical libraries like Eigen, Ceres Solver, or write custom solvers.
std::array<double, 2> LegModel::inverse(const std::array<double, 2>& pos, const std::string &joint) {
    using namespace std::complex_literals;
    double abs_pos = std::sqrt(pos[0]*pos[0] + pos[1]*pos[1]);
    if (joint == "G"){
        theta = inv_G_dist_poly(abs_pos);
        beta = std::atan2(pos[1], pos[0]) - std::atan2(-abs_pos, 0);    // atan2(y, x)
    } else if (joint == "O_r"){
        // Foot arc centre: on the leg axis, R closer to the hip than G.
        theta = inv_G_dist_poly(abs_pos + R);
        beta = std::atan2(pos[1], pos[0]) - std::atan2(-abs_pos, 0);
    } else if (joint == "U_l" || joint == "U_r"){
        theta = inv_U_dist_poly(abs_pos);
        double U_x_beta0, U_y_beta0;
        if (joint == "U_l"){
            U_x_beta0 = U_l_poly[0](theta);
            U_y_beta0 = U_l_poly[1](theta);
        } else {    // Ur
            U_x_beta0 = U_r_poly[0](theta);
            U_y_beta0 = U_r_poly[1](theta);    
        }//end if else
        beta = std::atan2(pos[1], pos[0]) - std::atan2(U_y_beta0, U_x_beta0);    // atan2(y, x)
    } else if (joint == "L_l" || joint == "L_r"){
        theta = inv_L_dist_poly(abs_pos);
        double L_x_beta0, L_y_beta0;
        if (joint == "L_l"){
            L_x_beta0 = L_l_poly[0](theta);
            L_y_beta0 = L_l_poly[1](theta);
        } else {    // Lr
            L_x_beta0 = L_r_poly[0](theta);
            L_y_beta0 = L_r_poly[1](theta);  
        }//end if else            
        beta = std::atan2(pos[1], pos[0]) - std::atan2(L_y_beta0, L_x_beta0);    // atan2(y, x)
    } else {
        throw std::runtime_error("joint needs to be 'G', 'O_r', 'U_l', 'U_r', 'L_l', or 'L_r'.");
    }//end if else

    return {theta, beta};
}//end inverse

std::array<double, 2> LegModel::move(double theta_in, double beta_in, std::array<double, 2> move_vec, double slope, bool contact_upper, bool contact_lower, double tol, size_t max_iter) {
    this->contact_map(theta_in, beta_in, slope=slope, contact_upper=contact_upper, contact_lower=contact_lower);
    int contact_rim = rim;
    if (slope != 0.0) {
        double x_new = move_vec[0]*cos(-slope) - move_vec[1]*sin(-slope);
        double y_new = move_vec[0]*sin(-slope) + move_vec[1]*cos(-slope);
        move_vec = {x_new, y_new};
    }//end if

    /* Contact point logic: solve in contact_map */
    // if (contact_upper) {
    //     contact_rim = rim;
    // } else {
    //     if (rim == 2 || rim == 3 || rim == 4) {
    //         contact_rim = rim;
    //     } else if (beta > 0) {
    //         contact_rim = 2;
    //     } else {
    //         contact_rim = 4;
    //     }//end if else
    // }//end if else

    // Use optimization solver to find d_theta and d_beta (analogous to fsolve)
    std::array<double, 2> guess_dq = {0.0, 0.0};    // d_theta, d_beta / initial guess = (0, 0)
    for (size_t iter = 0; iter < max_iter; ++iter) {
        std::array<double, 2> cost = this->objective(guess_dq, {theta, beta}, move_vec, contact_rim);     // 计算当前函数值
        Eigen::Vector2d cost_vec(cost[0], cost[1]);

        double norm_cost = cost_vec.norm();          // 计算残差范数
        if (norm_cost < tol) {                // 判断收敛
            //std::cout << "Converged after " << iter << " iterations.\n";
            break;
        }//end if

        // computeJacobian, 数值计算雅可比矩阵
        double epsilon = 1e-6;
        Eigen::Matrix2d Jac;
        for (size_t i = 0; i < 2; ++i) {
            std::array<double, 2> dq_eps = guess_dq;
            dq_eps[i] += epsilon;  // 对第 i 个变量加一个小扰动
            std::array<double, 2> cost_eps = this->objective(dq_eps, {theta, beta}, move_vec, contact_rim);
            Eigen::Vector2d cost_eps_vec(cost_eps[0], cost_eps[1]);
            Jac.col(i) = (cost_eps_vec - cost_vec) / epsilon;  // 数值差分计算导数
        }//end for

        Eigen::Vector2d dq = Jac.partialPivLu().solve(-cost_vec);   // 解线性方程 Jac * dq = -cost_vec

        if (dq.norm() < tol) {             // 判断步长是否足够小
            //std::cout << "Converged after " << iter << " iterations.\n";
            break;
        }//end if

        // 更新解
        guess_dq[0] += dq[0];
        guess_dq[1] += dq[1];

        if (iter == max_iter-1) {
            // throw std::runtime_error("Newton solver did not converge.");
            std::cout << "LegModel::move: Newton solver cost " << norm_cost << std::endl;
        }//end if
    }//end for

    // update theta, beta
    theta += guess_dq[0];
    beta  += guess_dq[1] + slope;
    return {theta, beta};
}//end move

std::array<double, 3> LegModel::move_3d(double theta_in, double beta_in, double gamma_in, std::array<double, 3> move_vec, double slope, double tol, size_t max_iter) {
    std::array<double, 3> current_q = {theta_in, beta_in, gamma_in};
    std::array<double, 3> guess_dq = {0.0, 0.0, 0.0};

    for (size_t iter = 0; iter < max_iter; ++iter) {
        std::array<double, 3> cost = this->objective_3d(guess_dq, current_q, move_vec, slope);
        Eigen::Vector3d cost_vec(cost[0], cost[1], cost[2]);

        if (cost_vec.norm() < tol) {
            break;
        }

        double epsilon = 1e-6;
        Eigen::Matrix3d Jac;
        for (size_t i = 0; i < 3; ++i) {
            std::array<double, 3> dq_eps = guess_dq;
            dq_eps[i] += epsilon;
            std::array<double, 3> cost_eps = this->objective_3d(dq_eps, current_q, move_vec, slope);
            Eigen::Vector3d cost_eps_vec(cost_eps[0], cost_eps[1], cost_eps[2]);
            Jac.col(i) = (cost_eps_vec - cost_vec) / epsilon;
        }

        Eigen::Vector3d dq = Jac.partialPivLu().solve(-cost_vec);
        if (dq.norm() < tol) {
            break;
        }

        guess_dq[0] += dq[0];
        guess_dq[1] += dq[1];
        guess_dq[2] += dq[2];

        if (iter == max_iter - 1) {
            std::cout << "LegModel::move_3d: Newton solver cost " << cost_vec.norm() << std::endl;
        }
    }

    theta = current_q[0] + guess_dq[0];
    beta  = current_q[1] + guess_dq[1];
    gamma = current_q[2] + guess_dq[2];
    return {theta, beta, gamma};
}//end move_3d

std::array<double, 2> LegModel::objective(const std::array<double, 2>& d_q, const std::array<double, 2>& current_q, const std::array<double, 2>& move_vec, int contact_rim) {
    using namespace std::complex_literals;
    std::array<double, 2> guessed_q = {current_q[0] + d_q[0], current_q[1] + d_q[1]};
    
    std::complex<double> current_F_exp, current_G_exp, current_U_exp, current_L_exp, 
                        guessed_F_exp, guessed_G_exp, guessed_U_exp, guessed_L_exp;
    std::array<double, 2> guessed_hip;
    if (contact_rim == 1) {
        // Left upper rim 
        current_F_exp = ( F_l_poly[0](current_q[0])+1i*F_l_poly[1](current_q[0]) ) *std::exp( std::complex<double>(0, current_q[1]) );
        current_U_exp = ( U_l_poly[0](current_q[0])+1i*U_l_poly[1](current_q[0]) ) *std::exp( std::complex<double>(0, current_q[1]) );
        guessed_F_exp = ( F_l_poly[0](guessed_q[0])+1i*F_l_poly[1](guessed_q[0]) ) *std::exp( std::complex<double>(0, guessed_q[1]) );
        guessed_U_exp = ( U_l_poly[0](guessed_q[0])+1i*U_l_poly[1](guessed_q[0]) ) *std::exp( std::complex<double>(0, guessed_q[1]) );
        double d_alpha = std::arg( -1i/(guessed_F_exp - guessed_U_exp) ) - std::arg( -1i/(current_F_exp - current_U_exp) );
        double roll_d = d_alpha * radius;
        std::array<double, 2> next_U = {current_U_exp.real() + roll_d, current_U_exp.imag()};
        guessed_hip = {next_U[0] - guessed_U_exp.real(), next_U[1] - guessed_U_exp.imag()}; // next_U - guessed_U
    } else if (contact_rim == 2) {
        // Left lower rim 
        current_G_exp = 1i*G_poly[1](current_q[0]) *std::exp( std::complex<double>(0, current_q[1]) );
        current_L_exp = ( L_l_poly[0](current_q[0])+1i*L_l_poly[1](current_q[0]) ) *std::exp( std::complex<double>(0, current_q[1]) );
        guessed_G_exp = 1i*G_poly[1](guessed_q[0]) *std::exp( std::complex<double>(0, guessed_q[1]) );
        guessed_L_exp = ( L_l_poly[0](guessed_q[0])+1i*L_l_poly[1](guessed_q[0]) ) *std::exp( std::complex<double>(0, guessed_q[1]) );
        double d_alpha = std::arg( -1i/(guessed_G_exp - guessed_L_exp) ) - std::arg( -1i/(current_G_exp - current_L_exp) );
        double roll_d = d_alpha * radius;
        std::array<double, 2> next_L = {current_L_exp.real() + roll_d, current_L_exp.imag()};
        guessed_hip = {next_L[0] - guessed_L_exp.real(), next_L[1] - guessed_L_exp.imag()}; // next_L - guessed_L
    } else if (contact_rim == 3) {
        // G
        current_G_exp = 1i*G_poly[1](current_q[0]) *std::exp( std::complex<double>(0, current_q[1]) );
        current_L_exp = ( L_r_poly[0](current_q[0])+1i*L_r_poly[1](current_q[0]) ) *std::exp( std::complex<double>(0, current_q[1]) );
        guessed_G_exp = 1i*G_poly[1](guessed_q[0]) *std::exp( std::complex<double>(0, guessed_q[1]) );
        guessed_L_exp = ( L_r_poly[0](guessed_q[0])+1i*L_r_poly[1](guessed_q[0]) ) *std::exp( std::complex<double>(0, guessed_q[1]) );
        double d_alpha = std::arg( -1i/(guessed_G_exp - guessed_L_exp) ) - std::arg( -1i/(current_G_exp - current_L_exp) );
        double roll_d = d_alpha * r;
        std::array<double, 2> next_G = {current_G_exp.real() + roll_d, current_G_exp.imag()};
        guessed_hip = {next_G[0] - guessed_G_exp.real(), next_G[1] - guessed_G_exp.imag()}; // next_G - guessed_G
    } else if (contact_rim == 4) {
        // Right lower rim 
        current_G_exp = 1i*G_poly[1](current_q[0]) *std::exp( std::complex<double>(0, current_q[1]) );
        current_L_exp = ( L_r_poly[0](current_q[0])+1i*L_r_poly[1](current_q[0]) ) *std::exp( std::complex<double>(0, current_q[1]) );
        guessed_G_exp = 1i*G_poly[1](guessed_q[0]) *std::exp( std::complex<double>(0, guessed_q[1]) );
        guessed_L_exp = ( L_r_poly[0](guessed_q[0])+1i*L_r_poly[1](guessed_q[0]) ) *std::exp( std::complex<double>(0, guessed_q[1]) );
        double d_alpha = std::arg( -1i/(guessed_G_exp - guessed_L_exp) ) - std::arg( -1i/(current_G_exp - current_L_exp) );
        double roll_d = d_alpha * radius;
        std::array<double, 2> next_L = {current_L_exp.real() + roll_d, current_L_exp.imag()};
        guessed_hip = {next_L[0] - guessed_L_exp.real(), next_L[1] - guessed_L_exp.imag()}; // next_L - guessed_L
    } else if (contact_rim == 5) {
        // Right upper rim 
        current_F_exp = ( F_r_poly[0](current_q[0])+1i*F_r_poly[1](current_q[0]) ) *std::exp( std::complex<double>(0, current_q[1]) );
        current_U_exp = ( U_r_poly[0](current_q[0])+1i*U_r_poly[1](current_q[0]) ) *std::exp( std::complex<double>(0, current_q[1]) );
        guessed_F_exp = ( F_r_poly[0](guessed_q[0])+1i*F_r_poly[1](guessed_q[0]) ) *std::exp( std::complex<double>(0, guessed_q[1]) );
        guessed_U_exp = ( U_r_poly[0](guessed_q[0])+1i*U_r_poly[1](guessed_q[0]) ) *std::exp( std::complex<double>(0, guessed_q[1]) );
        double d_alpha = std::arg( -1i/(guessed_F_exp - guessed_U_exp) ) - std::arg( -1i/(current_F_exp - current_U_exp) );
        double roll_d = d_alpha * radius;
        std::array<double, 2> next_U = {current_U_exp.real() + roll_d, current_U_exp.imag()};
        guessed_hip = {next_U[0] - guessed_U_exp.real(), next_U[1] - guessed_U_exp.imag()}; // next_U - guessed_U
    } else {
        throw std::runtime_error("The leg doesn't contact ground.");
    }//end if else
    
    // Return the result of the objective function
    return {guessed_hip[0] - move_vec[0], guessed_hip[1] - move_vec[1]};
}//end objective

std::array<double, 3> LegModel::objective_3d(const std::array<double, 3> &d_q, const std::array<double, 3> &current_q, const std::array<double, 3> &move_vec, double slope) {
    using namespace std::complex_literals;

    std::array<double, 3> guessed_q = {current_q[0] + d_q[0], current_q[1] + d_q[1], current_q[2] + d_q[2]};

    // I_r is fixed on the foot relative to O_r. J_r belongs to the upper rim
    // and moves relative to O_r when theta changes, creating spurious rolling.
    std::complex<double> current_I_exp = (I_r_poly[0](current_q[0]) + 1i * I_r_poly[1](current_q[0])) * std::exp(std::complex<double>(0.0, current_q[1]));
    std::complex<double> current_O_exp = (O_r_poly[0](current_q[0]) + 1i * O_r_poly[1](current_q[0])) * std::exp(std::complex<double>(0.0, current_q[1]));
    std::complex<double> guessed_I_exp = (I_r_poly[0](guessed_q[0]) + 1i * I_r_poly[1](guessed_q[0])) * std::exp(std::complex<double>(0.0, guessed_q[1]));
    std::complex<double> guessed_O_exp = (O_r_poly[0](guessed_q[0]) + 1i * O_r_poly[1](guessed_q[0])) * std::exp(std::complex<double>(0.0, guessed_q[1]));

    double d_alpha = std::arg(-1i / (guessed_I_exp - guessed_O_exp)) - std::arg(-1i / (current_I_exp - current_O_exp));

    this->contact_map_3d(current_q[0], current_q[1], current_q[2], slope, true, true);
    std::array<double, 3> current_contact = contact_p_3d;
    // Rolling happens on the circle the contact point traces about the wheel axis.
    double roll_d = d_alpha * contact_radius;

    this->contact_map_3d(guessed_q[0], guessed_q[1], guessed_q[2], slope, true, true);
    std::array<double, 3> guessed_contact = contact_p_3d;

    std::array<double, 3> next_contact = {current_contact[0] + roll_d, current_contact[1], current_contact[2]};
    std::array<double, 3> guessed_hip = {
        next_contact[0] - guessed_contact[0],
        next_contact[1] - guessed_contact[1],
        next_contact[2] - guessed_contact[2]
    };

    return {
        guessed_hip[0] - move_vec[0],
        guessed_hip[1] - move_vec[1],
        guessed_hip[2] - move_vec[2]
    };
}

// 
