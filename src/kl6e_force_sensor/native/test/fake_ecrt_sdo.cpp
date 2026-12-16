// Test-only symbols: this executable does not link libethercat or open devices.
#include <ecrt.h>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <string>
#include <thread>

namespace {
unsigned group=0;
const std::string mode=std::getenv("SDO_FAKE_MODE") ? std::getenv("SDO_FAKE_MODE") : "changing";
}
extern "C" {
float ecrt_read_real(const void* data) {
    const uint32_t bits=EC_READ_U32(data);
    float value;
    std::memcpy(&value,&bits,sizeof(value));
    return value;
}
void ecrt_write_real(void* data,float value) {
    uint32_t bits;
    std::memcpy(&bits,&value,sizeof(bits));
    EC_WRITE_U32(data,bits);
}
ec_master_t* ecrt_open_master(unsigned int) {
    if (mode=="open_error") return nullptr;
    return reinterpret_cast<ec_master_t*>(1);
}
void ecrt_release_master(ec_master_t*) {}
int ecrt_master_get_slave(ec_master_t*,uint16_t,ec_slave_info_t* info) {
    std::memset(info,0,sizeof(*info));
    info->vendor_id=mode=="wrong_slave" ? 1 : 0x00000666;
    info->product_code=0x26483052;
    return 0;
}
int ecrt_master_sdo_upload(ec_master_t*,uint16_t,uint16_t index,uint8_t subindex,
                          uint8_t* target,size_t size,size_t* result_size,uint32_t* abort) {
    if (index!=0x6000 || subindex<3 || subindex>8 || size!=4) std::abort();
    if (subindex==3) ++group;
    std::this_thread::sleep_for(std::chrono::microseconds(mode=="slow" ? 4500 : 500));
    *abort=0; *result_size=4;
    if (mode=="faults") {
        if (group==2 && subindex==3) return -ETIMEDOUT;
        if (group==3 && subindex==4) { *abort=0x05040000; return -EIO; }
        if (group==4 && subindex==5) { *result_size=2; return 0; }
        if (group==6 && subindex==7) return -EREMOTEIO;
    }
    float value=float(subindex-2);
    if (subindex>=6) value/=100;
    if (mode!="fixed" && group>5) {
        if (subindex==3) value+=5;
        if (subindex==7) value+=.5f;
    }
    if (mode=="faults" && group==5 && subindex==6)
        value=std::numeric_limits<float>::quiet_NaN();
    EC_WRITE_REAL(target,value);
    return 0;
}
}
