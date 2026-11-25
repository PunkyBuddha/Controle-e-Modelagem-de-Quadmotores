// =============================================================================
// Simulação de controle de posição do Crazyflie (controle linear + IBKS/INDI)
//
// Tradução para C++ do script MATLAB "Crazyflie_INDI_simulation.m".
// A lógica do laço de controle/simulação é idêntica à original. Os resultados
// são gravados em um arquivo CSV para plotagem posterior (ex.: plotar_csv.py).
//
// Compilação:
//     g++ -O2 -std=c++17 -o crazyflie_indi_simulation crazyflie_indi_simulation.cpp
//
// Uso:
//     ./crazyflie_indi_simulation [lemniscata|pringles|posicionamento] [saida.csv]
// =============================================================================

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

using Vec2 = std::array<double, 2>;
using Vec3 = std::array<double, 3>;
using Mat2 = std::array<std::array<double, 2>, 2>;

static constexpr double PI = 3.14159265358979323846;

// ----------------------------- utilidades 2x2 --------------------------------
static double sat(double x, double lim = 1.0) { return std::min(std::max(x, -lim), lim); }
static double deg2rad(double d) { return d * PI / 180.0; }
static double sign(double x) { return (x > 0) - (x < 0); }

static Mat2 mul(const Mat2& A, const Mat2& B) {
    Mat2 C{};
    for (int i = 0; i < 2; ++i)
        for (int j = 0; j < 2; ++j)
            C[i][j] = A[i][0] * B[0][j] + A[i][1] * B[1][j];
    return C;
}
static Vec2 mul(const Mat2& A, const Vec2& v) {
    return {A[0][0] * v[0] + A[0][1] * v[1], A[1][0] * v[0] + A[1][1] * v[1]};
}
static Mat2 inv(const Mat2& A) {
    const double det = A[0][0] * A[1][1] - A[0][1] * A[1][0];
    return {{{A[1][1] / det, -A[0][1] / det}, {-A[1][0] / det, A[0][0] / det}}};
}
static Mat2 diag(double a, double b) { return {{{a, 0.0}, {0.0, b}}}; }
static Vec2 operator+(const Vec2& a, const Vec2& b) { return {a[0] + b[0], a[1] + b[1]}; }
static Vec2 operator-(const Vec2& a, const Vec2& b) { return {a[0] - b[0], a[1] - b[1]}; }

// --------------------------- planejador de movimento -------------------------
struct Referencia { Vec3 Xd, Xd_dot, Xd_2dot; };

static Referencia planejador(double t, double w, const std::string& tipo) {
    Referencia r{};
    if (tipo == "posicionamento") {
        r.Xd = {0.0, 0.0, 1.0};
        r.Xd_dot = {0.0, 0.0, 0.0};
        r.Xd_2dot = {0.0, 0.0, 0.0};
    } else if (tipo == "pringles") {
        r.Xd = {std::sin(w * t), std::cos(w * t), 1 + 0.25 * std::sin(2 * w * t)};
        r.Xd_dot = {std::cos(w * t) * w, -std::sin(w * t) * w, 0.25 * std::cos(2 * w * t) * 2 * w};
        r.Xd_2dot = {-std::sin(w * t) * w * w, -std::cos(w * t) * w * w,
                     -0.25 * std::sin(2 * w * t) * 4 * w * w};
    } else {  // lemniscata (padrão)
        r.Xd = {std::sin(w * t), std::sin(2 * w * t), 1.0};
        r.Xd_dot = {std::cos(w * t) * w, std::cos(2 * w * t) * 2 * w, 0.0};
        r.Xd_2dot = {-std::sin(w * t) * w * w, -std::sin(2 * w * t) * 4 * w * w, 0.0};
    }
    return r;
}

// ------------------------------- amostra salva -------------------------------
struct Amostra {
    double t;
    Vec3 pd, pr, pveld, pvelr, paccd, paccr;
    std::array<double, 4> pu, pibks;
    double psid, psir;
};

int main(int argc, char** argv) {
    const std::string trajetoria = (argc > 1) ? argv[1] : "lemniscata";
    const std::string arquivo = (argc > 2) ? argv[2] : "resultados_cpp.csv";
    if (trajetoria != "lemniscata" && trajetoria != "pringles" && trajetoria != "posicionamento") {
        std::cerr << "Trajetoria invalida: " << trajetoria
                  << " (use lemniscata | pringles | posicionamento)\n";
        return 1;
    }

    // timers
    const double T_exp = 60.0;        // Tempo de experimento
    const double T_run = 1.0 / 30.0;  // Período do experimento

    // Estados
    Vec3 X{0, 0, 0}, X_dot{0, 0, 0}, X_2dot{0, 0, 0};
    double psi = 0.0;
    Vec2 nuo{0, 0};

    // Parametros
    const double w = (2 * PI) / 30;
    const double theta_max = deg2rad(10);
    const double phi_max = deg2rad(10);
    const double psi_max = deg2rad(100);
    const double z_max = 1.0;

    // Ganhos
    const Mat2 Kd = diag(3, 6);
    const Mat2 Kp = diag(4.5, 8.5);
    const Mat2 Ku = diag(.88, .88);
    const Mat2 Kv = diag(0.18227, 0.17095);
    const double Kz = 1.0;
    const double K_psi = 1.0;

    // Equivalente a 0:T_run:T_exp do MATLAB
    const int n_passos = static_cast<int>(std::lround(T_exp / T_run)) + 1;
    std::vector<Amostra> log;
    log.reserve(n_passos);

    for (int k = 0; k < n_passos; ++k) {
        const double t = k * T_run;
        const Vec3 X_2dot_ant = X_2dot;  // Recebe aceleração anterior

        // ---------------- PLANEJADOR DE MOVIMENTO ----------------
        const Referencia ref = planejador(t, w, trajetoria);
        const Vec3& Xd = ref.Xd;
        const Vec3& Xd_dot = ref.Xd_dot;
        const Vec3& Xd_2dot = ref.Xd_2dot;
        const Vec2 psid{std::atan2(Xd_dot[1], Xd_dot[0]), 0.0};  // Orientação desejada

        // ---------------- LEI DE CONTROLE ----------------
        const Mat2 R{{{std::cos(psi), -std::sin(psi)}, {std::sin(psi), std::cos(psi)}}};

        const Vec3 X_til{Xd[0] - X[0], Xd[1] - X[1], Xd[2] - X[2]};                    // Erro de posição
        const Vec3 X_dot_til{Xd_dot[0] - X_dot[0], Xd_dot[1] - X_dot[1], Xd_dot[2] - X_dot[2]};  // Erro de velocidade

        // Aceleração de referência
        const Vec2 x_2dot_ref = Vec2{Xd_2dot[0], Xd_2dot[1]} +
                                mul(Kd, Vec2{X_dot_til[0], X_dot_til[1]}) +
                                mul(Kp, Vec2{X_til[0], X_til[1]});

        const Mat2 RKu = mul(R, Ku);
        const Mat2 iRKu = inv(RKu);
        Vec2 nu = mul(iRKu, x_2dot_ref + mul(Kv, Vec2{X_dot[0], X_dot[1]}));    // Lei linear
        Vec2 nui = nuo + mul(iRKu, x_2dot_ref - Vec2{X_2dot_ant[0], X_2dot_ant[1]});  // Lei IBKS

        const double theta = sat(nu[0] / theta_max);   // Saturação de +-1 em theta
        const double phi = sat(nu[1] / phi_max);       // Saturação de +-1 em phi
        const double thetai = sat(nui[0] / theta_max);
        const double phii = sat(nui[1] / phi_max);

        nu = {theta, phi};
        nui = {thetai, phii};
        nuo = nui;

        // ---------------- Controle em z ----------------
        double Z_dot_ref = Xd_dot[2] + Kz * X_til[2];  // Velocidade de referência em z
        Z_dot_ref = sat(Z_dot_ref / z_max);           // Saturação de +-1 m/s em z
        X_dot[2] = Z_dot_ref;

        // ---------------- Controle de orientação ----------------
        double psi_til = psid[0] - psi;  // Erro em psi
        if (std::abs(psi_til) > PI)      // Otimização de caminho
            psi_til = psi_til - sign(psi_til) * 2 * PI;

        double psi_dot_ref = psid[1] + K_psi * psi_til;  // Vel. de referência em psi
        psi_dot_ref = sat(psi_dot_ref / psi_max);       // Limitador em psi

        const std::array<double, 4> u{theta, -phi, Z_dot_ref, psi_dot_ref};     // Linear
        const std::array<double, 4> ui{thetai, -phii, Z_dot_ref, psi_dot_ref};  // IBKS

        // X_2dot(1:2) = R*Ku*nu;  (alternativa linear)
        const Vec2 acc = mul(RKu, nui);
        X_2dot[0] = sat(acc[0]);
        X_2dot[1] = sat(acc[1]);

        // ---------------- SIMULAÇÃO (Euler) ----------------
        X_dot[0] += X_2dot[0] * T_run;  // acc -> vel
        X_dot[1] += X_2dot[1] * T_run;
        X[0] += X_dot[0] * T_run;       // vel -> pos
        X[1] += X_dot[1] * T_run;
        X[2] += X_dot[2] * T_run;       // vel -> pos em z
        psi += psi_dot_ref * T_run;     // psi_dot -> psi

        log.push_back({t, Xd, X, Xd_dot, X_dot, Xd_2dot, X_2dot, u, ui, psid[0], psi});
    }

    // ---------------- Erro euclidiano ----------------
    double soma = 0.0, maximo = 0.0;
    for (const auto& a : log) {
        const double d = std::hypot(a.pd[0] - a.pr[0], a.pd[1] - a.pr[1]);
        soma += d;
        maximo = std::max(maximo, d);
    }
    std::printf("Erro euclidiano xy: medio = %.4f m, maximo = %.4f m\n", soma / log.size(), maximo);

    // ---------------- Gravação CSV ----------------
    std::ofstream f(arquivo);
    if (!f) {
        std::cerr << "Nao foi possivel abrir " << arquivo << "\n";
        return 1;
    }
    f << "tempo,xd,yd,zd,x,y,z,vxd,vyd,vzd,vx,vy,vz,axd,ayd,azd,ax,ay,az,"
         "u_theta,u_phi,u_z,u_psi,ui_theta,ui_phi,ui_z,ui_psi,psid,psi\n";
    f << std::setprecision(17);
    auto w3 = [&f](const Vec3& v) { f << ',' << v[0] << ',' << v[1] << ',' << v[2]; };
    for (const auto& a : log) {
        f << a.t;
        w3(a.pd); w3(a.pr); w3(a.pveld); w3(a.pvelr); w3(a.paccd); w3(a.paccr);
        for (double v : a.pu) f << ',' << v;
        for (double v : a.pibks) f << ',' << v;
        f << ',' << a.psid << ',' << a.psir << '\n';
    }
    std::cout << "Resultados gravados em " << arquivo << " (" << log.size() << " amostras)\n";
    return 0;
}

