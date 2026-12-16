// Read-only, standalone benchmark. No master reservation/activation, PDO, ROS,
// SDO writes, or per-axis subprocesses. The IgH master service handles mailboxes.
#include <ecrt.h>
#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
constexpr int64_t ns_per_s=1000000000LL;
constexpr std::array<const char*,6> axes{"Fx_N","Fy_N","Fz_N","Mx_Nm","My_Nm","Mz_Nm"};
volatile std::sig_atomic_t running=1;
void stop(int) { running=0; }
int64_t clock_ns(clockid_t clock) {
    timespec ts{};
    if (clock_gettime(clock,&ts)) throw std::runtime_error("clock_gettime failed");
    return int64_t(ts.tv_sec)*ns_per_s+ts.tv_nsec;
}
void sleep_until(int64_t ns) {
    timespec ts{static_cast<time_t>(ns/ns_per_s),static_cast<long>(ns%ns_per_s)};
    int rc;
    do { rc=clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&ts,nullptr); }
    while (rc==EINTR && running);
    if (rc && rc!=EINTR) throw std::runtime_error("clock_nanosleep failed");
}
struct Options {
    unsigned master=0, position=0;
    double rate=50., duration=30., budget_ms=20.;
    std::string output;
};
double number(const std::string& text) {
    size_t end=0;
    const double v=std::stod(text,&end);
    if (end!=text.size() || !std::isfinite(v)) throw std::invalid_argument("invalid number: "+text);
    return v;
}
unsigned integer(const std::string& text) {
    const double v=number(text);
    if (v<0 || v>65535 || std::floor(v)!=v) throw std::invalid_argument("invalid master/position");
    return static_cast<unsigned>(v);
}
void help() {
    std::cout<<"KL6E standalone native SDO benchmark (no ROS)\n"
      "  --master N             Master index (default 0)\n"
      "  --position N           Slave position (default 0)\n"
      "  --rate HZ              Target group rate; 0 = no pacing (default 50)\n"
      "  --duration SEC         0 = until Ctrl+C (default 30)\n"
      "  --group-budget-ms MS   Timing threshold only, NOT cancellation (default 20)\n"
      "  --output PATH          New CSV; also creates PATH.summary.json\n"
      "Reads only 0x6000:03..08. Sequential axes are not a synchronous snapshot.\n"
      "Blocking SDO timeout is controlled by IgH/device. Stop/duration may wait for a call.\n";
}
Options parse(int argc,char** argv) {
    Options o;
    for (int i=1;i<argc;++i) {
        const std::string key=argv[i];
        if (i+1>=argc) throw std::invalid_argument("missing value for "+key);
        const std::string value=argv[++i];
        if (key=="--master") o.master=integer(value);
        else if (key=="--position") o.position=integer(value);
        else if (key=="--rate") o.rate=number(value);
        else if (key=="--duration") o.duration=number(value);
        else if (key=="--group-budget-ms") o.budget_ms=number(value);
        else if (key=="--output") o.output=value;
        else throw std::invalid_argument("unknown option: "+key);
    }
    if (o.rate<0 || (o.rate>0 && (o.rate<.001 || o.rate>10000)) ||
        o.duration<0 || o.duration>1e8 || o.budget_ms<=0 || o.budget_ms>1e9)
        throw std::invalid_argument("require rate=0 or .001..10000, duration=0..1e8, budget>0");
    if (o.output.empty()) o.output="ft_sdo_data/sdo_benchmark_"+std::to_string(clock_ns(CLOCK_REALTIME))+".csv";
    return o;
}
struct FileCloser { void operator()(FILE* file) const { std::fclose(file); } };
using File=std::unique_ptr<FILE,FileCloser>;
File new_file(const std::string& path) {
    auto* file=std::fopen(path.c_str(),"wx");
    if (!file) throw std::runtime_error("cannot create "+path+": "+std::strerror(errno));
    return File(file);
}
void check_file(FILE* f) {
    if (std::fflush(f) || std::ferror(f)) throw std::runtime_error("output write/flush failed");
}
struct Distribution {
    uint64_t n=0;
    double mean=0, m2=0;
    std::vector<double> values;
    void add(double v) {
        ++n; const double delta=v-mean; mean+=delta/n; m2+=delta*(v-mean);
        values.push_back(v);
    }
    void prepare() { std::sort(values.begin(),values.end()); }
    double percentile(double p) const {
        if (!n) return 0;
        const double index=p*(values.size()-1);
        const size_t lo=static_cast<size_t>(index), hi=std::min(lo+1,values.size()-1);
        return values[lo]+(index-lo)*(values[hi]-values[lo]);
    }
    void json(FILE* f) const {
        if (!n) { std::fputs("null",f); return; }
        std::fprintf(f,"{\"count\":%llu,\"min\":%.9g,\"mean\":%.9g,\"p50\":%.9g,"
          "\"p95\":%.9g,\"p99\":%.9g,\"max\":%.9g}",
          static_cast<unsigned long long>(n),values.front(),mean,percentile(.5),
          percentile(.95),percentile(.99),values.back());
    }
};
struct AxisStats {
    uint64_t n=0;
    double mean=0,m2=0,min=0,max=0;
    void add(float value) {
        if (!n) min=max=value;
        min=std::min(min,double(value)); max=std::max(max,double(value));
        ++n; const double delta=value-mean; mean+=delta/n; m2+=delta*(value-mean);
    }
};
struct Result {
    uint64_t sequence=0;
    int64_t begin=0,end=0,stamp=0;
    std::array<float,6> values{};
    std::array<double,6> axis_ms{};
    unsigned completed=0,attempted=0,failed_subindex=0;
    int error=0;
    uint32_t abort=0;
    std::string status="ok";
    bool ok() const { return status=="ok"; }
    double ms() const { return (end-begin)/1e6; }
};
bool timeout_error(int rc,uint32_t abort) {
    return rc==-ETIMEDOUT || abort==0x05040000U;
}
Result read_group(ec_master_t* master,const Options& o,uint64_t sequence,int64_t finish) {
    Result r; r.sequence=sequence; r.begin=clock_ns(CLOCK_MONOTONIC);
    const auto wall=clock_ns(CLOCK_REALTIME);
    for (unsigned i=0;i<6;++i) {
        if (!running || clock_ns(CLOCK_MONOTONIC)>=finish) { r.status="interrupted"; break; }
        uint8_t data[4]{}; size_t size=0; uint32_t abort=0;
        const auto begin=clock_ns(CLOCK_MONOTONIC);
        const int rc=ecrt_master_sdo_upload(master,static_cast<uint16_t>(o.position),
            0x6000,static_cast<uint8_t>(i+3),data,sizeof(data),&size,&abort);
        r.axis_ms[i]=(clock_ns(CLOCK_MONOTONIC)-begin)/1e6;
        ++r.attempted;
        r.error=rc; r.abort=abort;
        if (rc==-EINTR && !running) r.status="interrupted";
        else if (rc) r.status=timeout_error(rc,abort) ? "timeout" : "sdo_error";
        else if (size!=sizeof(data)) r.status="bad_size";
        else {
            r.values[i]=EC_READ_REAL(data);
            if (!std::isfinite(r.values[i])) r.status="nonfinite";
            else ++r.completed;
        }
        if (!r.ok()) { r.failed_subindex=i+3; break; }
    }
    r.end=clock_ns(CLOCK_MONOTONIC);
    r.stamp=wall+(r.end-r.begin)/2;  // Host polling midpoint, not device sampling time.
    return r;
}
struct Stats {
    uint64_t attempts=0,ok=0,errors=0,timeouts=0,interrupted=0,over_budget=0,missed=0,changes=0;
    uint64_t run=0,longest_run=0;
    int64_t run_start=0,last_valid=0,longest_unchanged_ns=0;
    bool have_previous=false;
    std::array<float,6> previous{};
    std::array<AxisStats,6> axes;
    Distribution all_group_ms,ok_group_ms,read_interval_ms;
    std::array<Distribution,6> axis_ms;
    void add(const Result& r,double budget) {
        ++attempts; all_group_ms.add(r.ms());
        for (unsigned i=0;i<r.attempted;++i) axis_ms[i].add(r.axis_ms[i]);
        if (r.ms()>budget) ++over_budget;
        if (r.ok()) {
            ++ok; ok_group_ms.add(r.ms());
            if (last_valid) read_interval_ms.add((r.end-last_valid)/1e6);
            last_valid=r.end;
            for (unsigned i=0;i<6;++i) axes[i].add(r.values[i]);
            if (!have_previous || r.values!=previous) {
                if (have_previous) ++changes;
                run=1; run_start=r.end;
            } else ++run;
            have_previous=true; previous=r.values;
            longest_run=std::max(longest_run,run);
            longest_unchanged_ns=std::max(longest_unchanged_ns,r.end-run_start);
        } else {
            if (r.status=="interrupted") ++interrupted;
            else { ++errors; if (r.status=="timeout") ++timeouts; }
            have_previous=false; run=0;  // Do not label an unobserved gap as identical data.
        }
    }
    void prepare() {
        all_group_ms.prepare(); ok_group_ms.prepare(); read_interval_ms.prepare();
        for (auto& d:axis_ms) d.prepare();
    }
};
void write_header(FILE* file) {
    std::fputs("sequence,timestamp_unix_ns,elapsed_s,read_duration_ms,completed_axes,",file);
    for (const auto* name:axes) std::fprintf(file,"%s,",name);
    std::fputs("Fx_read_ms,Fy_read_ms,Fz_read_ms,Mx_read_ms,My_read_ms,Mz_read_ms,"
      "over_budget,status,failed_subindex,return_code,abort_code\n",file);
}
void write_row(FILE* file,const Result& r,int64_t start,double budget) {
    std::fprintf(file,"%llu,%lld,%.9f,%.6f,%u,",static_cast<unsigned long long>(r.sequence),
      static_cast<long long>(r.stamp),(r.end-start)/double(ns_per_s),r.ms(),r.completed);
    for (unsigned i=0;i<6;++i) {
        if (i<r.completed) std::fprintf(file,"%.9g",double(r.values[i]));
        std::fputc(',',file);
    }
    for (unsigned i=0;i<6;++i) {
        if (i<r.attempted) std::fprintf(file,"%.6f",r.axis_ms[i]);
        std::fputc(',',file);
    }
    std::fprintf(file,"%d,%s,%u,%d,0x%08X\n",r.ms()>budget,r.status.c_str(),r.failed_subindex,r.error,r.abort);
}
void summary(FILE* file,const Stats& s,const Options& o,double elapsed) {
    std::fprintf(file,"{\n  \"schema_version\":1,\n  \"master\":%u,\n  \"position\":%u,\n"
      "  \"target_hz\":%.9g,\n  \"group_budget_ms\":%.9g,\n  \"elapsed_sec\":%.9g,\n"
      "  \"attempted_groups\":%llu,\n  \"valid_groups\":%llu,\n  \"failed_groups\":%llu,\n"
      "  \"timeout_errors\":%llu,\n  \"interrupted_groups\":%llu,\n  \"over_budget_groups\":%llu,\n"
      "  \"missed_target_slots\":%llu,\n  \"actual_valid_hz\":%.9g,\n"
      "  \"changed_vectors\":%llu,\n  \"longest_identical_run\":%llu,\n"
      "  \"longest_identical_sec\":%.9g,\n  \"timestamp_source\":\"host_poll_midpoint\",\n"
      "  \"note\":\"Sequential SDO uploads; no hardware timestamp or synchronous-axis guarantee. "
      "Timeout count only includes explicit ETIMEDOUT/0x05040000; other failures may hide timeouts. "
      "Budget does not cancel blocking calls. Identical values alone do not prove a device stall.\",\n"
      "  \"all_group_read_ms\":",
      o.master,o.position,o.rate,o.budget_ms,elapsed,
      static_cast<unsigned long long>(s.attempts),static_cast<unsigned long long>(s.ok),
      static_cast<unsigned long long>(s.errors),static_cast<unsigned long long>(s.timeouts),
      static_cast<unsigned long long>(s.interrupted),static_cast<unsigned long long>(s.over_budget),
      static_cast<unsigned long long>(s.missed),elapsed>0 ? s.ok/elapsed : 0.,
      static_cast<unsigned long long>(s.changes),static_cast<unsigned long long>(s.longest_run),
      s.longest_unchanged_ns/double(ns_per_s));
    s.all_group_ms.json(file); std::fputs(",\n  \"valid_group_read_ms\":",file);
    s.ok_group_ms.json(file); std::fputs(",\n  \"valid_group_interval_ms\":",file);
    s.read_interval_ms.json(file); std::fputs(",\n  \"axes\":{",file);
    for (unsigned i=0;i<6;++i) {
        if (i) std::fputc(',',file);
        std::fprintf(file,"\n    \"%s\":{\"sdo_read_ms\":",axes[i]); s.axis_ms[i].json(file);
        const auto& a=s.axes[i];
        if (!a.n) std::fputs(",\"values\":null}",file);
        else std::fprintf(file,",\"values\":{\"min\":%.9g,\"max\":%.9g,\"peak_to_peak\":%.9g,"
          "\"mean\":%.9g,\"std\":%.9g}}",a.min,a.max,a.max-a.min,a.mean,std::sqrt(std::max(0.,a.m2/a.n)));
    }
    std::fputs("\n  }\n}\n",file);
}
int collect(const Options& o) {
    // Open once without reserve/activate. No configured process image or application-owned bus loop.
    std::unique_ptr<ec_master_t,decltype(&ecrt_release_master)> master(ecrt_open_master(o.master),ecrt_release_master);
    if (!master) throw std::runtime_error("cannot open master; check service and /dev/EtherCAT permissions");
    ec_slave_info_t slave{};
    if (ecrt_master_get_slave(master.get(),static_cast<uint16_t>(o.position),&slave))
        throw std::runtime_error("cannot query slave; check link and slave position");
    if (slave.vendor_id!=0x00000666 || slave.product_code!=0x26483052)
        throw std::runtime_error("slave does not match the KL6E vendor/product used by this workspace");
    const auto parent=std::filesystem::path(o.output).parent_path();
    if (!parent.empty()) std::filesystem::create_directories(parent);
    // Refuse either existing output, including an earlier run's summary.
    if (std::filesystem::exists(o.output) || std::filesystem::exists(o.output+".summary.json"))
        throw std::runtime_error("output or summary already exists; choose a new filename");
    auto csv=new_file(o.output), report=new_file(o.output+".summary.json");
    write_header(csv.get()); check_file(csv.get());
    struct sigaction action{}; action.sa_handler=stop; sigemptyset(&action.sa_mask);
    if (sigaction(SIGINT,&action,nullptr) || sigaction(SIGTERM,&action,nullptr))
        throw std::runtime_error("cannot install signal handler");
    const int64_t start=clock_ns(CLOCK_MONOTONIC);
    const int64_t finish=o.duration>0 ? start+static_cast<int64_t>(o.duration*ns_per_s) : std::numeric_limits<int64_t>::max();
    const int64_t period=o.rate>0 ? static_cast<int64_t>(ns_per_s/o.rate) : 0;
    int64_t next=start,next_print=start+ns_per_s;
    Stats s;
    std::cout<<"CSV: "<<std::filesystem::absolute(o.output)<<"\nSummary: "<<o.output<<".summary.json\n"
      "Read-only SDO 0x6000:03..08; master="<<o.master<<" position="<<o.position
      <<" target="<<o.rate<<"Hz (0=unpaced), budget="<<o.budget_ms<<"ms\n"
      "Keep still first, then apply/release force and torque to inspect response.\n"
      "Budget is not a timeout setting; Ctrl+C may wait for an in-progress IgH call.\n"<<std::flush;
    while (running && clock_ns(CLOCK_MONOTONIC)<finish) {
        if (period) sleep_until(std::min(next,finish));
        if (!running || clock_ns(CLOCK_MONOTONIC)>=finish) break;
        const auto r=read_group(master.get(),o,s.attempts+1,finish);
        s.add(r,o.budget_ms); write_row(csv.get(),r,start,o.budget_ms); check_file(csv.get());
        const auto now=clock_ns(CLOCK_MONOTONIC);
        if (now>=next_print) {
            std::cout<<std::fixed<<std::setprecision(3)<<"t="<<(now-start)/double(ns_per_s)
              <<"s valid="<<s.ok<<" actual="<<s.ok*double(ns_per_s)/(now-start)
              <<"Hz read="<<r.ms()<<"ms status="<<r.status<<" over_budget="<<s.over_budget
              <<" errors="<<s.errors<<" explicit_timeouts="<<s.timeouts<<" values=";
            if (r.ok()) for (float v:r.values) std::cout<<v<<' ';
            else std::cout<<"incomplete (see CSV)";
            std::cout<<" same_run="<<s.run<<'\n'<<std::flush;
            next_print=now+ns_per_s;
        }
        if (period) {
            next+=period;
            if (now>next) {
                const auto slots=(now-next)/period+1;
                s.missed+=slots; next+=slots*period;
            }
        }
    }
    const double elapsed=(clock_ns(CLOCK_MONOTONIC)-start)/double(ns_per_s);
    s.prepare(); summary(report.get(),s,o,elapsed); check_file(report.get());
    std::cout<<"Finished: valid="<<s.ok<<"/"<<s.attempts<<" actual_valid_hz="<<s.ok/elapsed
      <<" errors="<<s.errors<<" explicit_timeouts="<<s.timeouts<<" over_budget="<<s.over_budget
      <<" missed_slots="<<s.missed<<" longest_identical_sec="<<s.longest_unchanged_ns/double(ns_per_s)<<'\n';
    if (s.ok_group_ms.n) std::cout<<"Valid six-axis read duration: p50="<<s.ok_group_ms.percentile(.5)
      <<"ms p95="<<s.ok_group_ms.percentile(.95)<<"ms p99="<<s.ok_group_ms.percentile(.99)
      <<"ms max="<<s.ok_group_ms.values.back()<<"ms\n";
    return s.errors || !s.ok ? 1 : 0;
}
}  // namespace

int main(int argc,char** argv) {
    try {
        for (int i=1;i<argc;++i) if (std::string(argv[i])=="--help") { help(); return 0; }
        return collect(parse(argc,argv));
    } catch (const std::exception& error) {
        std::cerr<<"SDO benchmark failed: "<<error.what()<<'\n'; return 1;
    }
}
