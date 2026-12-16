// Fixed PDO layout supplied by ethercat cstruct for KL6E-C50 revision 0x00020111.
#include <ecrt.h>
#include <array>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <chrono>

namespace {
constexpr uint32_t vendor = 0x00000666, product = 0x26483052;
constexpr uint64_t ns_per_s = 1000000000ULL;
volatile std::sig_atomic_t running = 1;
void stop(int) { running = 0; }
uint64_t now_ns(clockid_t clock) {
    timespec t{};
    clock_gettime(clock, &t);
    return uint64_t(t.tv_sec) * ns_per_s + t.tv_nsec;
}
struct Options {
    unsigned master = 0, position = 0, cycle_us = 1000;
    double rate = 50, duration = 60;
    uint16_t dc_assign = 0; // Disabled until vendor AssignActivate is known.
    std::string output;
};
void help() {
    std::cout << "KL6E-C50 IgH PDO logger\n"
        "  --output PATH       CSV file; existing files are preserved\n"
        "  --rate HZ           Record frequency (default 50)\n"
        "  --duration SEC      Duration including startup; 0 until Ctrl+C (default 60)\n"
        "  --cycle-us US       Bus cycle in microseconds (default 1000)\n"
        "  --master N          Master index (default 0)\n"
        "  --position N        Slave position, alias 0 (default 0)\n"
        "  --dc-assign HEX     Vendor-confirmed DC AssignActivate; omitted = no DC\n";
}
unsigned integer(const std::string& text, unsigned max, int base = 10) {
    size_t end = 0;
    if (text.empty() || text[0] == '-') throw std::runtime_error("invalid unsigned integer");
    unsigned long value = std::stoul(text, &end, base);
    if (end != text.size() || value > max) throw std::runtime_error("integer out of range");
    return static_cast<unsigned>(value);
}
double number(const std::string& text) {
    size_t end = 0;
    double value = std::stod(text, &end);
    if (end != text.size() || !std::isfinite(value)) throw std::runtime_error("invalid number");
    return value;
}
Options parse(int argc, char** argv) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        std::string key = argv[i];
        if (i + 1 >= argc) throw std::runtime_error("missing value for " + key);
        std::string val = argv[++i];
        if (key == "--output") o.output = val;
        else if (key == "--rate") o.rate = number(val);
        else if (key == "--duration") o.duration = number(val);
        else if (key == "--cycle-us") o.cycle_us = integer(val, 1000000);
        else if (key == "--master") o.master = integer(val, 65535);
        else if (key == "--position") o.position = integer(val, 65535);
        else if (key == "--dc-assign") o.dc_assign = integer(val, 65535, 16);
        else throw std::runtime_error("unknown option " + key);
    }
    if (o.cycle_us == 0 || o.rate < 0.001 || o.rate > 1e6 / o.cycle_us || o.duration < 0)
        throw std::runtime_error("require cycle-us > 0, 0.001 <= rate <= bus rate, duration >= 0");
    if (o.output.empty()) o.output = "logs/kl6e_pdo_" + std::to_string(now_ns(CLOCK_REALTIME)) + ".csv";
    return o;
}
struct Sample {
    uint64_t epoch_ns, elapsed_ns, cycle, lateness_ns;
    uint32_t status, system_time, working_counter;
    std::array<float, 6> values;
};
// Single producer/single consumer: disk I/O never runs on the bus thread.
struct Queue {
    static constexpr size_t capacity = 8192;
    std::array<Sample, capacity> data{};
    std::atomic<size_t> head{0}, tail{0};
    bool push(const Sample& s) {
        auto h = head.load(std::memory_order_relaxed);
        auto next = (h + 1) % capacity;
        if (next == tail.load(std::memory_order_acquire)) return false;
        data[h] = s;
        head.store(next, std::memory_order_release);
        return true;
    }
    bool pop(Sample& s) {
        auto t = tail.load(std::memory_order_relaxed);
        if (t == head.load(std::memory_order_acquire)) return false;
        s = data[t];
        tail.store((t + 1) % capacity, std::memory_order_release);
        return true;
    }
};
struct Master {
    ec_master_t* ptr;
    ~Master() { if (ptr) ecrt_release_master(ptr); }
};

int collect(const Options& o) {
    Master master{ecrt_request_master(o.master)};
    if (!master.ptr) throw std::runtime_error("cannot request master; check master service, permissions and other PDO clients");
    auto* domain = ecrt_master_create_domain(master.ptr);
    auto* sc = ecrt_master_slave_config(master.ptr, 0, o.position, vendor, product);
    if (!domain || !sc) throw std::runtime_error("cannot create domain/slave configuration");
    ec_pdo_entry_info_t entries[] = {
        {0x7010,1,1}, {0x7010,2,1}, {0,0,14},
        {0x6000,1,32}, {0x6000,2,32}, {0x6000,3,32}, {0x6000,4,32},
        {0x6000,5,32}, {0x6000,6,32}, {0x6000,7,32}, {0x6000,8,32}
    };
    ec_pdo_info_t pdos[] = {{0x1601,3,entries}, {0x1a00,8,entries+3}};
    ec_sync_info_t syncs[] = {
        {0,EC_DIR_OUTPUT,0,nullptr,EC_WD_DISABLE},
        {1,EC_DIR_INPUT,0,nullptr,EC_WD_DISABLE},
        {2,EC_DIR_OUTPUT,1,pdos,EC_WD_ENABLE},
        {3,EC_DIR_INPUT,1,pdos+1,EC_WD_DISABLE},
        {0xff,EC_DIR_INVALID,0,nullptr,EC_WD_DEFAULT}
    };
    if (ecrt_slave_config_pdos(sc, EC_END, syncs)) throw std::runtime_error("PDO configuration failed");
    unsigned offsets[8]{}, led_offset = 0, led_bit = 0;
    // Register SM2 too: it requires cyclic outputs with its watchdog enabled.
    ec_pdo_entry_reg_t regs[10]{};
    regs[0] = {0,static_cast<uint16_t>(o.position),vendor,product,0x7010,1,&led_offset,&led_bit};
    for (unsigned i = 0; i < 8; ++i)
        regs[i+1] = {0,static_cast<uint16_t>(o.position),vendor,product,0x6000,
            static_cast<uint8_t>(i+1),&offsets[i],nullptr};
    if (ecrt_domain_reg_pdo_entry_list(domain, regs)) throw std::runtime_error("PDO entry registration failed");
    if (ecrt_master_set_send_interval(master.ptr, o.cycle_us))
        throw std::runtime_error("cannot set master send interval");
    if (o.dc_assign) {
        if (ecrt_slave_config_dc(sc, o.dc_assign, o.cycle_us * 1000U, 0, 0, 0))
            throw std::runtime_error("cannot configure DC");
        if (ecrt_master_select_reference_clock(master.ptr, sc)) throw std::runtime_error("cannot select DC reference");
    }
    if (ecrt_master_activate(master.ptr)) throw std::runtime_error("master activation failed");
    auto* pd = ecrt_domain_data(domain);
    if (!pd) throw std::runtime_error("no domain memory");
    // Zero the 16-bit LED output (including the gap), never send a zero command.
    EC_WRITE_U16(pd + led_offset, 0);
    if (led_bit != 0) throw std::runtime_error("unexpected LED layout");
    auto parent = std::filesystem::path(o.output).parent_path();
    if (!parent.empty()) std::filesystem::create_directories(parent);
    FILE* file = std::fopen(o.output.c_str(), "wx");
    if (!file) throw std::runtime_error("cannot create CSV: " + std::string(std::strerror(errno)));
    std::fprintf(file, "timestamp_unix_ns,elapsed_s,cycle,cycle_lateness_us,systemStatus,systemTime,Fx_N,Fy_N,Fz_N,Mx_Nm,My_Nm,Mz_Nm,working_counter,status\n");
    Queue queue;
    std::atomic<bool> done{false}, disk_error{false};
    uint64_t written = 0;
    std::thread writer;
    try {
        writer = std::thread([&] {
            while (true) {
                Sample s{};
                if (!queue.pop(s)) {
                    if (done.load(std::memory_order_acquire)) {
                        if (!queue.pop(s)) break;
                    } else {
                        std::this_thread::sleep_for(std::chrono::milliseconds(2));
                        continue;
                    }
                }
                std::fprintf(file, "%llu,%.9f,%llu,%.3f,%u,%u,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%u,ok\n",
                    static_cast<unsigned long long>(s.epoch_ns), s.elapsed_ns / 1e9,
                    static_cast<unsigned long long>(s.cycle), s.lateness_ns / 1e3,
                    s.status, s.system_time, s.values[0], s.values[1], s.values[2],
                    s.values[3], s.values[4], s.values[5], s.working_counter);
                if (std::fflush(file) != 0 || std::ferror(file)) { disk_error.store(true); break; }
                ++written;
            }
        });
    } catch (...) { std::fclose(file); throw; }
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    const uint64_t start = now_ns(CLOCK_MONOTONIC), epoch = now_ns(CLOCK_REALTIME);
    const uint64_t period = uint64_t(o.cycle_us) * 1000;
    const uint64_t log_period = static_cast<uint64_t>(ns_per_s / o.rate);
    uint64_t next = start + period, next_log = start;
    uint64_t cycles = 0, invalid = 0, dropped = 0, missed = 0, nonfinite = 0;
    uint64_t first_record = 0, last_record = 0, queued = 0;
    int last_op = -1, last_wc = -1;
    bool sleep_error = false, bus_error = false;
    std::cout << "CSV: " << o.output << "\nBus target: " << 1e6/o.cycle_us
        << " Hz; record target: " << o.rate << " Hz; DC: "
        << (o.dc_assign ? "enabled" : "not configured (requires device support for this mode)")
        << "\nCtrl+C to stop.\n" << std::flush;
    while (running && !disk_error.load()) {
        timespec deadline{static_cast<time_t>(next/ns_per_s),static_cast<long>(next%ns_per_s)};
        int rc;
        do { rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, nullptr); }
        while (rc == EINTR && running);
        if (!running) break;
        if (rc) { sleep_error = true; break; }
        const uint64_t now = now_ns(CLOCK_MONOTONIC), elapsed = now - start;
        if (o.duration > 0 && elapsed / 1e9 >= o.duration) break;
        ++cycles;
        if (o.dc_assign)
            ecrt_master_application_time(master.ptr, epoch - 946684800ULL*ns_per_s + elapsed);
        if (ecrt_master_receive(master.ptr) < 0 || ecrt_domain_process(domain) < 0) {
            bus_error = true; break;
        }
        ec_domain_state_t ds{};
        ec_slave_config_state_t ss{};
        if (ecrt_domain_state(domain, &ds) < 0 || ecrt_slave_config_state(sc, &ss) < 0) {
            bus_error = true; break;
        }
        if (last_op != int(ss.operational) || last_wc != int(ds.wc_state)) {
            std::cerr << "slave online=" << ss.online << " OP=" << ss.operational
                << " AL=0x" << std::hex << ss.al_state << std::dec
                << " WKC=" << ds.working_counter << " WC_state=" << ds.wc_state << '\n';
            last_op = ss.operational; last_wc = ds.wc_state;
        }
        if (!ss.operational || ds.wc_state != EC_WC_COMPLETE) ++invalid;
        else if (now >= next_log) {
            Sample s{};
            s.epoch_ns = epoch + elapsed; s.elapsed_ns = elapsed; s.cycle = cycles;
            s.lateness_ns = now - next; s.status = EC_READ_U32(pd + offsets[0]);
            s.system_time = EC_READ_U32(pd + offsets[1]); s.working_counter = ds.working_counter;
            bool finite = true;
            for (unsigned i = 0; i < 6; ++i) {
                s.values[i] = EC_READ_REAL(pd + offsets[i+2]);
                finite = finite && std::isfinite(s.values[i]);
            }
            if (!finite) ++nonfinite;
            else if (!queue.push(s)) ++dropped;
            else {
                if (!queued) first_record = now;
                last_record = now; ++queued;
            }
            // Drop expired record slots rather than writing bursts of old data.
            next_log += ((now - next_log) / log_period + 1) * log_period;
        }
        if (o.dc_assign) {
            ecrt_master_sync_reference_clock(master.ptr);
            ecrt_master_sync_slave_clocks(master.ptr);
        }
        if (ecrt_domain_queue(domain) < 0 || ecrt_master_send(master.ptr) < 0) {
            bus_error = true; break;
        }
        next += period;
        auto end = now_ns(CLOCK_MONOTONIC);
        if (end > next) {
            auto skipped = (end - next) / period + 1;
            missed += skipped; next += skipped * period;
        }
    }
    done.store(true, std::memory_order_release);
    writer.join();
    if (std::fclose(file)) disk_error.store(true);
    std::cout << "Saved=" << written << " invalid_bus_cycles=" << invalid
        << " missed_bus_slots=" << missed << " queue_drops=" << dropped
        << " nonfinite_samples=" << nonfinite << '\n';
    if (queued > 1) std::cout << "Record frequency=" << (queued-1)*1e9/(last_record-first_record) << " Hz\n";
    if (!written) std::cerr << "No valid samples: check OP, WKC, PDO layout and device DC requirements.\n";
    if (bus_error) std::cerr << "IgH API communication/state query failed.\n";
    return !written || disk_error.load() || dropped || nonfinite || sleep_error || bus_error ? 1 : 0;
}
} // namespace

int main(int argc, char** argv) {
    try {
        for (int i = 1; i < argc; ++i)
            if (std::string(argv[i]) == "--help") { help(); return 0; }
        return collect(parse(argc, argv));
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << '\n';
        return 1;
    }
}
