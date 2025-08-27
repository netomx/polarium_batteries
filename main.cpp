// polarium_info.cpp
// g++ -O2 -o polarium_info polarium_info.cpp -lmodbus
#include <string>
#include <vector>
#include <cstdint>
#include <cctype>
#include <ctime>
#include <cstdio>
#include <cstdlib>
#include <cerrno>
#include <sstream>
#include "modbus.h"

// ---------------- Direcciones ----------------
constexpr int A1_START = 0xFF24; // 16 regs -> Market Name (ASCII, BE)
constexpr int A1_END   = 0xFF33;

constexpr int A2_START = 0xFF34; // 11 regs -> Incell Serial Text (ASCII, SWAP)
constexpr int A2_END   = 0xFF3E;

// Identificación extra
constexpr int SIG_START = 0x002D; // 0x002D..0x0030 (4 regs -> 64-bit)
constexpr int SIG_END   = 0x0030;

constexpr int PROTO_VER = 0x0031; // 1 reg -> u16

constexpr int FW_START  = 0x0032; // 0x0032..0x0033 (2 regs -> u32 UNIX time)
constexpr int FW_END    = 0x0033;

constexpr int NOM_CAP   = 0x0038; // 1 reg -> cAh (centi-Ah)

constexpr int LIFE_START= 0x003C; // 0x003C..0x003D (2 regs -> u32 seconds)
constexpr int LIFE_END  = 0x003D;

// Métricas solicitadas
constexpr int REG_STATUS      = 0x0000; // bitfield
constexpr int REG_SOC_CENT    = 0x0001; // c%  (centésimas de %)
constexpr int REG_BAT_CV      = 0x0004; // cV  (centésimas de volt)
constexpr int REG_CUR_CA      = 0x0006; // cA  (centésimas de amp; int16 con signo)
constexpr int REG_MINCELL_MV  = 0x0007; // mV
constexpr int REG_MAXCELL_MV  = 0x0008; // mV
constexpr int REG_MINTEMP_DC  = 0x000A; // d°C (décimas; int16 con signo)
constexpr int REG_MAXTEMP_DC  = 0x000B; // d°C (décimas; int16 con signo)
// ---- Status bits (Alarm/Indicator Flags) ----
constexpr uint16_t ST_CB_TRIPPED            = 0x0001; // Bit 0
constexpr uint16_t ST_ANTI_THEFT            = 0x0002; // Bit 1
constexpr uint16_t ST_SHORT_CIRCUIT         = 0x0004; // Bit 2
constexpr uint16_t ST_OC_DISCHARGE          = 0x0008; // Bit 3
constexpr uint16_t ST_OVER_TEMP             = 0x0010; // Bit 4
constexpr uint16_t ST_UNDER_VOLT            = 0x0020; // Bit 5
constexpr uint16_t ST_OVER_VOLT             = 0x0040; // Bit 6
constexpr uint16_t ST_DCH_BLOCKED           = 0x0080; // Bit 7
// Bit 8 no definido en tu tabla
constexpr uint16_t ST_UNDER_TEMP            = 0x0200; // Bit 9
constexpr uint16_t ST_OC_CHARGE             = 0x0400; // Bit 10
constexpr uint16_t ST_CHG_BLOCKED           = 0x0800; // Bit 11

constexpr uint16_t ST_KNOWN_MASK =
    ST_CB_TRIPPED | ST_ANTI_THEFT | ST_SHORT_CIRCUIT | ST_OC_DISCHARGE |
    ST_OVER_TEMP | ST_UNDER_VOLT | ST_OVER_VOLT | ST_DCH_BLOCKED |
    ST_UNDER_TEMP | ST_OC_CHARGE | ST_CHG_BLOCKED;


constexpr uint64_t EXPECTED_SIGNATURE = 0x6A43ACF47A912546ULL;

// ---------------- Estructura de salida ----------------
struct PolariumInfo {
    // Texto identificación
    std::string market;        // A1 (BE)
    std::string serial;        // A2 (SWAP)

    // Identificación numérica
    uint64_t    signature = 0; // 64-bit
    uint16_t    proto_ver = 0; // 1 -> V1
    uint32_t    fw_unix   = 0; // UNIX time
    std::string fw_utc;

    // Especificaciones
    double      nominal_Ah = 0.0; // cAh/100
    uint32_t    lifetime_s = 0;   // sec
    std::string lifetime_hms;

    // Métricas en vivo
    uint16_t    status_raw = 0;
    std::string status_desc;

    double      soc_percent = 0.0;     // c%/100
    double      batt_V      = 0.0;     // cV/100
    double      current_A   = 0.0;     // cA/100 (signed)
    double      min_cell_V  = 0.0;     // mV/1000
    double      max_cell_V  = 0.0;     // mV/1000
    double      min_temp_C  = 0.0;     // dC/10 (signed)
    double      max_temp_C  = 0.0;     // dC/10 (signed)
         // Derivados de status (resumen)
    bool dch_blocked = false;
    bool chg_blocked = false;
    bool cb_tripped  = false;

        bool st_undervolt = false;
        bool st_overvolt  = false;
        bool st_under_temp = false;
        bool st_over_temp = false;
        bool st_oc_discharge = false;
        bool st_oc_charge = false;
        bool st_short_circuit = false;
        bool st_anti_theft = false;
};

// ---------------- Helpers Modbus/conv ----------------
static inline bool read_regs(modbus_t* ctx, int start, int count, std::vector<uint16_t>& out) {
    out.assign(count, 0);
    int rc = modbus_read_registers(ctx, start, count, out.data());
    return rc == count;
}

static std::string regs_to_ascii_until_nul(const std::vector<uint16_t>& regs, bool swap_per_word) {
    std::string out; out.reserve(regs.size()*2);
    for (uint16_t w : regs) {
        unsigned char a = swap_per_word ? (w & 0xFF) : (w >> 8);
        unsigned char b = swap_per_word ? (w >> 8)   : (w & 0xFF);
        if (a == 0x00) break; out.push_back((char)a);
        if (b == 0x00) break; out.push_back((char)b);
    }
    while (!out.empty() && std::isspace((unsigned char)out.back())) out.pop_back();
    return out;
}

static inline uint32_t u32_from_2regs_BE(uint16_t w0, uint16_t w1) {
    return (uint32_t(w0) << 16) | uint32_t(w1);
}
static inline uint64_t u64_from_4regs_BE(uint16_t w0, uint16_t w1, uint16_t w2, uint16_t w3) {
    return (uint64_t(w0) << 48) | (uint64_t(w1) << 32) | (uint64_t(w2) << 16) | uint64_t(w3);
}
static std::string unix_to_utc(uint32_t t) {
    std::time_t tt = (std::time_t)t;
    std::tm g = *std::gmtime(&tt);
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d UTC",
                  g.tm_year + 1900, g.tm_mon + 1, g.tm_mday,
                  g.tm_hour, g.tm_min, g.tm_sec);
    return std::string(buf);
}
static std::string secs_to_dd_hh_mm_ss(uint32_t s) {
    uint32_t d = s / 86400; s %= 86400;
    uint32_t h = s / 3600;  s %= 3600;
    uint32_t m = s / 60;    s %= 60;
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%u:%02u:%02u:%02u", d, h, m, s);
    return std::string(buf);
}

// ---------------- Decodificador de status ----------------
// Basado en tu ejemplo 0x0881: CB tripped + DCH alarm + CHG alarm.
// Marcamos esos bits y listamos cualquier otro bit activo como "bitN".
static std::string decode_status(uint16_t s) {
    struct Item { uint16_t bit; const char* name; };
    static const Item MAP[] = {
        {ST_CB_TRIPPED,  "Circuit Breaker Alarm"},
        {ST_ANTI_THEFT,  "Anti-Theft Alarm"},
        {ST_SHORT_CIRCUIT,"Short Circuit Alarm"},
        {ST_OC_DISCHARGE,"Over-Current Discharge Alarm"},
        {ST_OVER_TEMP,   "Over-Temperature Alarm"},
        {ST_UNDER_VOLT,  "Under-Voltage Alarm"},
        {ST_OVER_VOLT,   "Over-Voltage Alarm"},
        {ST_DCH_BLOCKED, "Discharge Blocked Alarm"},
        {ST_UNDER_TEMP,  "Under-Temperature Alarm"},
        {ST_OC_CHARGE,   "Over-Current Charge Alarm"},
        {ST_CHG_BLOCKED, "Charge Blocked Alarm"},
    };

    std::vector<std::string> flags;
    for (const auto& it : MAP) {
        if (s & it.bit) flags.emplace_back(it.name);
    }

    // Señala bits desconocidos (no mapeados), incluido el posible bit 8 si aparece
    uint16_t unknown = s & ~ST_KNOWN_MASK;
    if (unknown) {
        for (int b = 0; b < 16; ++b) {
            uint16_t m = (uint16_t)1u << b;
            if (unknown & m) {
                char buf[16];
                std::snprintf(buf, sizeof(buf), "bit%d", b);
                flags.emplace_back(buf);
            }
        }
    }

    if (flags.empty()) return "OK";
    std::string out;
    for (size_t i=0; i<flags.size(); ++i) {
        if (i) out += ", ";
        out += flags[i];
    }
    return out;
}

static std::string status_brief(uint16_t s) {
    std::vector<std::string> parts;

    // Bloqueos (lo que pediste ver explícito)
    if (s & ST_DCH_BLOCKED) parts.emplace_back("DCH bloqueado");
    if (s & ST_CHG_BLOCKED) parts.emplace_back("CHG bloqueado");

    // Info útil compacta adicional
    if (s & ST_CB_TRIPPED)  parts.emplace_back("CB disparado");
    if (s & ST_UNDER_VOLT)  parts.emplace_back("UV");
    if (s & ST_OVER_VOLT)   parts.emplace_back("OV");
    if (s & ST_UNDER_TEMP)  parts.emplace_back("UT");
    if (s & ST_OVER_TEMP)   parts.emplace_back("OT");
    if (s & ST_OC_DISCHARGE)parts.emplace_back("OC-DCH");
    if (s & ST_OC_CHARGE)   parts.emplace_back("OC-CHG");
    if (s & ST_SHORT_CIRCUIT) parts.emplace_back("SC");
    if (s & ST_ANTI_THEFT)  parts.emplace_back("Anti-theft");

    if (parts.empty()) return "OK";
    std::string out;
    for (size_t i=0;i<parts.size();++i) { if (i) out += " | "; out += parts[i]; }
    return out;
}


// ---------------- Lector principal ----------------
bool read_polarium_info(modbus_t* ctx, PolariumInfo& out) {
    // A1: Market (BE)
    {
        const int n = A1_END - A1_START + 1;
        std::vector<uint16_t> regs;
        if (!read_regs(ctx, A1_START, n, regs)) return false;
        out.market = regs_to_ascii_until_nul(regs, /*swap_per_word=*/false);
    }
    // A2: Serial (SWAP)
    {
        const int n = A2_END - A2_START + 1;
        std::vector<uint16_t> regs;
        if (!read_regs(ctx, A2_START, n, regs)) return false;
        out.serial = regs_to_ascii_until_nul(regs, /*swap_per_word=*/true);
    }
    // Signature 64-bit
    {
        const int n = SIG_END - SIG_START + 1; // 4
        std::vector<uint16_t> r; if (!read_regs(ctx, SIG_START, n, r)) return false;
        out.signature = u64_from_4regs_BE(r[0], r[1], r[2], r[3]);
    }
    // Protocol version
    {
        std::vector<uint16_t> r; if (!read_regs(ctx, PROTO_VER, 1, r)) return false;
        out.proto_ver = r[0];
    }
    // Firmware UNIX time
    {
        const int n = FW_END - FW_START + 1; // 2
        std::vector<uint16_t> r; if (!read_regs(ctx, FW_START, n, r)) return false;
        out.fw_unix = u32_from_2regs_BE(r[0], r[1]);
        out.fw_utc  = unix_to_utc(out.fw_unix);
    }
    // Nominal capacity (cAh -> Ah)
    {
        std::vector<uint16_t> r; if (!read_regs(ctx, NOM_CAP, 1, r)) return false;
        out.nominal_Ah = static_cast<double>(r[0]) / 100.0;
    }
    // Lifetime (seconds)
    {
        const int n = LIFE_END - LIFE_START + 1; // 2
        std::vector<uint16_t> r; if (!read_regs(ctx, LIFE_START, n, r)) return false;
        out.lifetime_s   = u32_from_2regs_BE(r[0], r[1]);
        out.lifetime_hms = secs_to_dd_hh_mm_ss(out.lifetime_s);
    }

    // --------- Métricas en vivo ---------
    {
        // Status
        std::vector<uint16_t> r; if (!read_regs(ctx, REG_STATUS, 1, r)) return false;
        out.status_raw = r[0];
        out.status_desc = decode_status(out.status_raw);
                out.dch_blocked = (out.status_raw & ST_DCH_BLOCKED);
                out.chg_blocked = (out.status_raw & ST_CHG_BLOCKED);
                out.cb_tripped  = (out.status_raw & ST_CB_TRIPPED);

                out.st_undervolt = (out.status_raw & ST_UNDER_VOLT);
                out.st_overvolt  = (out.status_raw & ST_OVER_VOLT);
                out.st_under_temp = (out.status_raw & ST_UNDER_TEMP);
                out.st_over_temp = (out.status_raw & ST_OVER_TEMP);
                out.st_oc_discharge = (out.status_raw & ST_OC_DISCHARGE);
                out.st_oc_charge = (out.status_raw & ST_OC_CHARGE);
                out.st_short_circuit = (out.status_raw & ST_SHORT_CIRCUIT);
                out.st_anti_theft = (out.status_raw & ST_ANTI_THEFT);
    }
    {
        // SOC c%
        std::vector<uint16_t> r; if (!read_regs(ctx, REG_SOC_CENT, 1, r)) return false;
        out.soc_percent = static_cast<double>(r[0]) / 100.0;
    }
    {
        // Battery Voltage cV
        std::vector<uint16_t> r; if (!read_regs(ctx, REG_BAT_CV, 1, r)) return false;
        out.batt_V = static_cast<double>(r[0]) / 100.0;
    }
    {
        // Current cA (int16 con signo)
        std::vector<uint16_t> r; if (!read_regs(ctx, REG_CUR_CA, 1, r)) return false;
        int16_t s = static_cast<int16_t>(r[0]);
        out.current_A = static_cast<double>(s) / 100.0;
    }
    {
        // Min/Max cell voltage mV
        std::vector<uint16_t> r; if (!read_regs(ctx, REG_MINCELL_MV, 2, r)) return false;
        out.min_cell_V = static_cast<double>(r[0]) / 1000.0;
        out.max_cell_V = static_cast<double>(r[1]) / 1000.0;
    }
    {
        // Min/Max cell temperature d°C (int16)
        std::vector<uint16_t> r; if (!read_regs(ctx, REG_MINTEMP_DC, 2, r)) return false;
        out.min_temp_C = static_cast<double>(static_cast<int16_t>(r[0])) / 10.0;
        out.max_temp_C = static_cast<double>(static_cast<int16_t>(r[1])) / 10.0;
    }

    return true;
}

// -------------------- main --------------------
int main(int argc, char* argv[]) {
    if (argc < 2 || argc > 3) {
        std::printf("Uso: %s <esclavo> [/dev/ttyUSB0]\n", argv[0]);
        return 1;
    }
    int slave = std::atoi(argv[1]);
    if (slave < 0 || slave > 247) {
        std::fprintf(stderr, "Error: esclavo invalido\n");
        return 1;
    }
    std::string port = (argc == 3) ? argv[2] : "/dev/ttyUSB0";

    modbus_t *ctx = modbus_new_rtu(port.c_str(), 115200, 'N', 8, 1);
    if (!ctx) {
        std::fprintf(stderr, "No se pudo crear contexto Modbus\n");
        return 1;
    }
    if (modbus_connect(ctx) == -1) {
        std::fprintf(stderr, "No se pudo abrir %s: %s\n", port.c_str(), modbus_strerror(errno));
        modbus_free(ctx);
        return 1;
    }
    if (modbus_set_slave(ctx, slave) != 0) {
        std::fprintf(stderr, "Error set_slave: %s\n", modbus_strerror(errno));
        modbus_close(ctx);
        modbus_free(ctx);
        return 1;
    }

    PolariumInfo info;
    if (!read_polarium_info(ctx, info)) {
        std::fprintf(stderr, "Fallo leyendo campos Polarium\n");
        modbus_close(ctx);
        modbus_free(ctx);
        return 2;
    }

    // ----- Impresión de resultados -----
    std::printf("Market (A1, BE):      \"%s\"\n", info.market.c_str());
    std::printf("Serial (A2, SWAP):    \"%s\"\n", info.serial.c_str());

    std::printf("Signature (0x002D..0x0030): 0x%016llX  %s\n",
                (unsigned long long)info.signature,
                (info.signature == EXPECTED_SIGNATURE ? "[OK]" : "[MISMATCH]"));

    std::printf("Protocol version:     %u", info.proto_ver);
    if (info.proto_ver == 1) std::printf(" (V1)");
    std::printf("\n");

    std::printf("Firmware (UNIX):      %u\n", info.fw_unix);
    std::printf("Firmware (UTC):       %s\n", info.fw_utc.c_str());

    std::printf("Nominal Capacity:     %.2f Ah\n", info.nominal_Ah);

    std::printf("Lifetime:             %u s  (%s)\n",
                info.lifetime_s, info.lifetime_hms.c_str());

    // Métricas en vivo
    std::printf("\n--- Métricas ---\n");
    std::printf("Status:               0x%04X  [%s]\n", info.status_raw, info.status_desc.c_str());
    std::printf("State of Charge:      %.2f %%\n", info.soc_percent);
    std::printf("Battery Voltage:      %.2f V\n", info.batt_V);
    std::printf("Current:              %.2f A\n", info.current_A);
    std::printf("Min/Max Cell Volt:    %.3f V / %.3f V\n", info.min_cell_V, info.max_cell_V);
    std::printf("Min/Max Cell Temp:    %.1f °C / %.1f °C\n", info.min_temp_C, info.max_temp_C);

        std::printf("Status (breve):       %s\n", status_brief(info.status_raw).c_str());
        std::printf("Bloqueos:             DCH=%s  CHG=%s   CBT=%s\n",
            info.dch_blocked ? "SI" : "NO",
            info.chg_blocked ? "SI" : "NO",
            info.cb_tripped  ? "DISPARADO" : "OK");
                        //);
        std::printf("                      UNV=%s  OVV=%s   UNT=%s\n",
                        info.st_undervolt ? "SI" : "NO",
                        info.st_overvolt  ? "SI" : "NO",
                        info.st_under_temp ? "SI" : "NO");
        std::printf("                      OVT=%s  OCD=%s   OCC=%s\n",
                        info.st_over_temp ? "SI" : "NO",
                        info.st_oc_discharge ? "SI" : "NO",
                        info.st_oc_charge ? "SI" : "NO");
        std::printf("                      SHC=%s  ANT=%s\n",
                        info.st_short_circuit ? "SI" : "NO",
                        info.st_anti_theft ? "SI" : "NO");


    modbus_close(ctx);
    modbus_free(ctx);
    return 0;
}
