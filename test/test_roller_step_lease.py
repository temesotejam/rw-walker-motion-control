"""Run the production queue, worker, register writes and renewals on a RAM I2C device."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
SRC = (ROOT / 'src/roller485_manager.cpp').read_text(encoding='utf-8')
HEADER = (ROOT / 'src/roller485_manager.h').read_text(encoding='utf-8')


def block(start, end):
    return SRC[SRC.index(start):SRC.index(end, SRC.index(start))]


PREFIX = r'''
#include <cassert>
#include <algorithm>
#include <atomic>
#include <deque>
#include <vector>
#include <cstring>
#include <cmath>
#include <cstdint>
#include "timing_deadline.h"
#include "step_energy_log.h"
using QueueHandle_t=void*; using TaskHandle_t=void*; using portMUX_TYPE=int;
using std::max;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)0)
#define portEXIT_CRITICAL(x) ((void)0)
constexpr int pdTRUE=1;
uint32_t now=UINT32_MAX-60000, positions=0;
uint32_t micros(){return now;}
int pdMS_TO_TICKS(int n){return n;} void vTaskDelay(int){} void ulTaskNotifyTake(int,int){} void xTaskNotifyGive(void*){}
std::deque<std::vector<uint8_t>> queue;
template<class T> bool xQueueSend(void*,const T* p,int){if(queue.size()>=4)return false;
  auto b=reinterpret_cast<const uint8_t*>(p);queue.emplace_back(b,b+sizeof(*p));return true;}
template<class T> bool xQueueReceive(void*,T* p,int){if(queue.empty())return false;
  std::memcpy(p,queue.front().data(),sizeof(*p));queue.pop_front();return true;}
void xQueueReset(void*){queue.clear();}
namespace Config { constexpr int ROLLER_MODE_CURRENT=3, ROLLER_CURRENT_RAW_PER_MA=100, ROLLER_IO_RECOVERY_ERROR_LIMIT=5,
  CURRENT_AUDIT_FAST_READ_PERIOD_US=1000, WHEEL_POSITION_READ_PERIOD_US=1000, WHEEL_SPEED_READ_PERIOD_US=1000,
  ROLLER_READ_PERIOD_MS=1,ROLLER_IO_RETRY_PERIOD_MS=10,I2C_SDA_PIN=2,I2C_SCL_PIN=1,I2C_HZ=400000,I2C_TIMEOUT_MS=5,ROLLER_ADDR=100; }
struct {void end(){} void begin(int,int){} void setClock(int){} void setTimeOut(int){}
  void beginTransmission(int){} int endTransmission(){return 0;}} Wire;
namespace RuntimeDiag {enum class Lane{Roller};enum class Phase{RollerInit,RollerIo,Wait};void phase(Lane,Phase){}void beat(Lane,int){} }
'''
MOCKS = r'''
std::vector<int> writes; uint8_t registers[256]{}; bool fail_setpoint=false;
bool Roller485Manager::writeU8(uint8_t reg,uint8_t val){writes.push_back(reg);registers[reg]=val;return true;}
bool Roller485Manager::writeI32(uint8_t reg,int32_t){writes.push_back(reg);return !fail_setpoint;}
bool Roller485Manager::readU8(uint8_t reg,uint8_t& out){out=registers[reg];return true;}
bool Roller485Manager::readI32(uint8_t,int32_t& out){out=800;return true;}
bool Roller485Manager::readCurrentFresh(bool){return true;}
bool Roller485Manager::readSpeedFresh(){return true;}
bool Roller485Manager::readPositionFresh(){++positions;return true;}
void Roller485Manager::beginCurrentAuditPulse(){} void Roller485Manager::endCurrentAuditPulse(){}
'''
MAIN = r'''
int main(){
  using namespace step_energy_log;
  Roller485Manager drive; drive.command_queue_=drive.io_task_handle_=&drive; drive.io_task_running_=true;
  std::vector<Write> results;
  drive.setStepWriteObserver(&results,[](void* p,uint32_t,const Write& row){static_cast<std::vector<Write>*>(p)->push_back(row);});
  auto cycle=[&]{drive.ioTaskLoop();};
  auto full=[] {return writes==std::vector<int>({REG_MODE,REG_CURRENT,REG_OUTPUT});};
  cycle();assert(results.back().kind==InitializeZero && full());writes.clear();
  uint32_t seq=0;
  now+=5000;assert(drive.setStepEnergyCurrentMa(300,&seq) && seq);cycle();
  assert(full() && results.back().sequence==seq && results.back().ok && drive.telemetry_.applied_current_mA==300);
  assert(drive.step_mode_output_verified_);writes.clear();
  now+=5000;assert(drive.setStepEnergyCurrentMa(300,&seq) && !seq);cycle();assert(writes.empty());
  now+=5000;assert(drive.setStepEnergyCurrentMa(-310,&seq) && seq);cycle();
  assert(writes==std::vector<int>{REG_CURRENT} && results.back().kind==SetpointOnly && results.back().sequence==seq);
  writes.clear();now+=49999;cycle();assert(writes.empty() && drive.command_mA_==-310);
  ++now;cycle();assert(full() && drive.command_mA_==0 && results.back().kind==LeaseZero && results.back().ok);
  auto observed=positions; now+=5000;cycle();assert(positions>observed);writes.clear();
  assert(drive.setStepEnergyCurrentMa(-310,&seq) && seq);cycle();assert(full());writes.clear();
  uint32_t a=0,b=0;assert(drive.setStepEnergyCurrentMa(150,&a));assert(drive.setStepEnergyCurrentMa(220,&b));
  assert(drive.setStepEnergyCurrentMa(0,&seq) && seq);assert(results.back().kind==CancelledBeforeWrite && results.back().sequence==b);
  assert(results[results.size()-2].sequence==a);cycle();assert(full() && results.back().ma==0 && results.back().sequence==seq);writes.clear();
  now+=5500;assert(drive.setStepEnergyCurrentMa(350,&seq));now+=50001;cycle();
  assert(writes.empty() && results.back().kind==ExpiredBeforeWrite && !results.back().ok && results.back().sequence==seq);
  assert(drive.setStepEnergyCurrentMa(350,&seq) && seq);cycle();assert(full());writes.clear();
  // Peripheral readback lost output enable. Force a full startup, even after successful prior writes.
  now+=5000; registers[REG_OUTPUT]=0;cycle();assert(!drive.step_mode_output_verified_);
  assert(drive.setStepEnergyCurrentMa(360,&seq));cycle();assert(full());writes.clear();now+=5000;cycle();
  assert(drive.step_mode_output_verified_);uint32_t previously_applied=drive.telemetry_.applied_command_sequence;
  fail_setpoint=true;assert(drive.setStepEnergyCurrentMa(370,&seq));cycle();
  assert(!results.back().ok && results.back().kind==SetpointOnly && results.back().sequence==seq);
  assert(drive.telemetry_.applied_command_sequence==previously_applied && !drive.io_task_ready_);
  fail_setpoint=false;writes.clear();cycle();assert(full() && results.back().kind==InitializeZero && !drive.command_mA_);
  // Historical pulse path keeps full config writes and does not install a lease.
  writes.clear();now+=5000;assert(drive.setCurrentMa(300,&seq));cycle();assert(full());writes.clear();
  now+=70000;cycle();assert(writes.empty() && drive.command_mA_==300);
  assert(drive.setCurrentMa(310,&seq));cycle();assert(full());
}
'''


def main():
    header = '\n'.join(line for line in HEADER.splitlines() if not line.startswith(('#include', '#pragma')))
    # Execute one complete iteration so the fixture can schedule independent control ticks and I/O stalls.
    worker = block('void Roller485Manager::ioTaskLoop()', 'void Roller485Manager::update()')
    worker = 'void Roller485Manager::ioTaskLoop(){\n' + worker[worker.index('  for (;;) {'):].replace('for (;;) {', 'for (int n=0;n<1;++n){', 1)
    source = (PREFIX + header.replace('private:', 'public:') + '\n' +
              block('static constexpr uint8_t REG_OUTPUT', 'bool Roller485Manager::begin()') +
              block('bool Roller485Manager::initializeIoOwner()', 'void Roller485Manager::ioTaskLoop()') + worker +
              block('void Roller485Manager::update()', 'uint32_t Roller485Manager::currentAgeUs') +
              SRC[SRC.index('void Roller485Manager::recordIo(bool ok)'):] + MOCKS + MAIN)
    with tempfile.TemporaryDirectory(prefix='walker-lease-') as tmp:
        cpp, exe = Path(tmp)/'lease.cpp', Path(tmp)/'lease.exe'
        cpp.write_text(source, encoding='utf-8')
        subprocess.run(['g++','-std=c++17','-O2','-I',str(ROOT/'src'),str(cpp),'-o',str(exe)],check=True)
        subprocess.run([str(exe)],check=True)


if __name__=='__main__':
    main()
