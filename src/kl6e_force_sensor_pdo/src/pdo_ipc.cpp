#include "kl6e_force_sensor_pdo/pdo_ipc.hpp"
#include <algorithm>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

namespace kl6e_pdo {
namespace {
constexpr uint32_t magic=0x4b4c3645, version=3;
// Same-host protocol, fixed width fields, no pointers or std::string on the wire.
struct PacketV1 {
  uint32_t magic_id=magic, protocol_version=1, bytes=sizeof(PacketV1), has_sample=0;
  uint64_t session=0, sent=0, drops=0;
  Sample sample{};
  uint64_t cycles=0, invalid_cycles=0, queued=0, queue_drops=0;
  uint64_t missed_slots=0, nonfinite=0, max_lateness_ns=0;
  uint32_t operational=0, al_state=0, working_counter=0, wc_state=0;
  uint32_t system_status=0, system_time=0;
  char error[256]{};
};
struct PacketV2 {
  PacketV1 base;
  TimingStats timing;
};
struct Packet {
  PacketV1 base;
  TimingStats timing;
  RecoveryStats recovery;
  Packet() { base.protocol_version=version; base.bytes=sizeof(Packet); }
};
sockaddr_un address(const std::string& path) {
  sockaddr_un addr{};
  if (path.empty() || path[0]!='/' || path.size()>=sizeof(addr.sun_path))
    throw std::invalid_argument("socket_path must be a short absolute filesystem path");
  addr.sun_family=AF_UNIX;
  std::memcpy(addr.sun_path,path.c_str(),path.size()+1);
  return addr;
}
std::runtime_error failure(const std::string& action) {
  return std::runtime_error(action+": "+std::strerror(errno));
}
class Receiver : public Source {
  int fd_=-1, lock_=-1;
  std::string path_;
  bool bound_=false, have_values_=false;
  Stats state_;
  std::array<float,6> values_{};
  uint32_t device_time_=0;
public:
  explicit Receiver(const std::string& path) : path_(path) {
    const auto addr=address(path);
    try {
      // The persistent lock file prevents two bridge processes from unlinking
      // each other's socket. Never follow symlinks or remove unrelated files.
      lock_=open((path+".lock").c_str(),O_CREAT|O_RDWR|O_CLOEXEC|O_NOFOLLOW,0600);
      if (lock_<0) throw failure("open socket lock");
      struct stat st{};
      if (fstat(lock_,&st) || !S_ISREG(st.st_mode) || st.st_uid!=geteuid())
        throw std::runtime_error("socket lock must be a regular file owned by bridge user");
      if (flock(lock_,LOCK_EX|LOCK_NB)) throw failure("another ROS bridge owns socket");
      if (lstat(path.c_str(),&st)==0) {
        if (!S_ISSOCK(st.st_mode) || st.st_uid!=geteuid())
          throw std::runtime_error("refusing to replace foreign/non-socket path");
        if (unlink(path.c_str())) throw failure("remove stale socket");
      } else if (errno!=ENOENT) throw failure("inspect socket path");
      fd_=socket(AF_UNIX,SOCK_DGRAM|SOCK_NONBLOCK|SOCK_CLOEXEC,0);
      if (fd_<0) throw failure("create receiving socket");
      if (bind(fd_,reinterpret_cast<const sockaddr*>(&addr),sizeof(addr)))
        throw failure("bind receiving socket");
      bound_=true;
      if (chmod(path.c_str(),0600)) throw failure("protect receiving socket");
    } catch (...) { cleanup(); throw; }
  }
  ~Receiver() override { cleanup(); }
  void cleanup() {
    if (fd_>=0) { close(fd_); fd_=-1; }
    if (bound_) { unlink(path_.c_str()); bound_=false; }
    if (lock_>=0) { close(lock_); lock_=-1; }
  }
  bool pop(Sample& sample) override {
    // Limit work even if a sender floods the socket. Publisher also bounds its drain.
    for (unsigned i=0;i<32;++i) {
      Packet wire{};
      auto& p=wire.base;
      auto size=recv(fd_,&wire,sizeof(wire),MSG_DONTWAIT|MSG_TRUNC);
      if (size<0) {
        if (errno==EAGAIN || errno==EWOULDBLOCK || errno==EINTR) return false;
        throw failure("receive PDO frame");
      }
      const bool legacy=size==sizeof(PacketV1) && p.protocol_version==1 && p.bytes==sizeof(PacketV1);
      const bool timing_only=size==sizeof(PacketV2) && p.protocol_version==2 && p.bytes==sizeof(PacketV2);
      const bool current=size==sizeof(Packet) && p.protocol_version==version && p.bytes==sizeof(Packet);
      if ((!legacy && !timing_only && !current) || p.magic_id!=magic || p.has_sample>1 || !p.session) {
        ++state_.ipc_invalid; continue;
      }
      const bool new_session=p.session!=state_.session;
      if (new_session) { have_values_=false; state_.sample_sequence=0; }
      state_.session=p.session;
      state_.ipc_sent=p.sent; state_.ipc_drops=p.drops;
      ++state_.ipc_received; state_.ipc_last_mono_ns=monotonic_ns();
      state_.cycles=p.cycles; state_.invalid_cycles=p.invalid_cycles;
      state_.queued=p.queued; state_.queue_drops=p.queue_drops;
      state_.missed_slots=p.missed_slots; state_.nonfinite=p.nonfinite;
      state_.max_lateness_ns=p.max_lateness_ns;
      state_.operational=p.operational!=0; state_.al_state=p.al_state;
      state_.working_counter=p.working_counter; state_.wc_state=p.wc_state;
      state_.system_status=p.system_status; state_.system_time=p.system_time;
      state_.timing=current || timing_only ? wire.timing : TimingStats{};
      state_.recovery=current ? wire.recovery : RecoveryStats{};
      state_.error.assign(p.error,strnlen(p.error,sizeof(p.error)));
      if (!p.has_sample) continue;  // Heartbeat must never become a force sample.
      if (!p.sample.sequence || p.sample.sequence<=state_.sample_sequence) {
        ++state_.ipc_invalid; continue;
      }
      if (state_.sample_sequence && p.sample.sequence>state_.sample_sequence+1)
        state_.sequence_gaps+=p.sample.sequence-state_.sample_sequence-1;
      state_.sample_sequence=p.sample.sequence;
      auto now=state_.ipc_last_mono_ns;
      if (!have_values_ || p.sample.values!=values_) state_.values_changed_mono_ns=now;
      if (!have_values_ || p.sample.system_time!=device_time_) state_.device_time_changed_mono_ns=now;
      values_=p.sample.values; device_time_=p.sample.system_time; have_values_=true;
      sample=p.sample;
      return true;
    }
    return false;
  }
  Stats stats() const override { return state_; }
};
}  // namespace

Sender::Sender(const std::string& path) : path_(path), session_(monotonic_ns()) {
  address(path);  // Validate before acquiring a resource.
  fd_=socket(AF_UNIX,SOCK_DGRAM|SOCK_NONBLOCK|SOCK_CLOEXEC,0);
  if (fd_<0) throw failure("create sending socket");
}
Sender::~Sender() { if (fd_>=0) close(fd_); }
bool Sender::send(const Sample* sample,const Stats& s) {
  Packet wire{};
  auto& p=wire.base;
  wire.timing=s.timing;
  wire.recovery=s.recovery;
  p.session=session_; p.sent=sent_+1; p.drops=drops_;
  if (sample) { p.has_sample=1; p.sample=*sample; }
  p.cycles=s.cycles; p.invalid_cycles=s.invalid_cycles; p.queued=s.queued;
  p.queue_drops=s.queue_drops; p.missed_slots=s.missed_slots;
  p.nonfinite=s.nonfinite; p.max_lateness_ns=s.max_lateness_ns;
  p.operational=s.operational; p.al_state=s.al_state;
  p.working_counter=s.working_counter; p.wc_state=s.wc_state;
  p.system_status=s.system_status; p.system_time=s.system_time;
  std::memcpy(p.error,s.error.data(),std::min(s.error.size(),sizeof(p.error)-1));
  const auto addr=address(path_);
  auto n=sendto(fd_,&wire,sizeof(wire),MSG_DONTWAIT|MSG_NOSIGNAL,
    reinterpret_cast<const sockaddr*>(&addr),sizeof(addr));
  if (n!=sizeof(wire)) { ++drops_; return false; }
  ++sent_; return true;
}
std::unique_ptr<Source> make_receiver(const std::string& path) {
  return std::make_unique<Receiver>(path);
}
}  // namespace kl6e_pdo
