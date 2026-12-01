"""Host regression tests: compile the actual firmware parser/scheduler with mocked HAL.
Does not drive hardware. Run: python tests/test_control_pipeline.py
Requires gcc on PATH. Build products live in the OS temporary directory.
"""
from pathlib import Path
import re, subprocess, tempfile, zipfile
ROOT = Path(__file__).resolve().parents[1]
FW = ROOT / 'stm32_code/main_ver/fdcan_h730'
def source(path): return path.read_bytes().decode('latin1').replace('\r\n', '\n')
def function(text, name):
    match = re.search(r'^(?:static )?(?:void|uint8_t|uint16_t) '+name+r'\([^;]*?\)[^\n{;]*\s*\{', text, re.M)
    assert match, name
    start = match.start(); opening = text.index('{', match.start()); depth = 1; end = opening + 1
    while depth:
        if text[end] == '{': depth += 1
        elif text[end] == '}': depth -= 1
        end += 1
    return text[start:end]
main = source(FW/'Core/Src/main.c')
lib = source(FW/'src/libelybot_fdcan/libelybot_fdcan.c')
builders = ['set_many_pos_int16', 'set_pos_int16', 'set_claw', 'set_motor_stop', 'set_motor_brake', 'read_motor_state_int16']
backup = ROOT/'before_frequency_changes.zip'
if backup.exists():
    with zipfile.ZipFile(backup) as z:
        old = z.read('stm32_code/main_ver/fdcan_h730/src/libelybot_fdcan/libelybot_fdcan.c').decode('latin1').replace('\r\n','\n')
    for name in builders: assert function(lib,name) == function(old,name), name + ' wire builder changed'
    print('PASS: all 6 active FDCAN command builders unchanged')
pre = r'''
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <assert.h>
#define ARM_MAX_MOTORS 31U
#define USART1 1
#define FDCAN1 1
#define HAL_OK 0
#define HAL_UART_STATE_READY 0
#define FDCAN_RX_FIFO0 0
#define MODE_POSITION 0x8080
#define FRAME_MAX_LEN 256
#define __DMB() ((void)0)
#define __disable_irq() ((void)0)
#define __set_PRIMASK(x) ((void)(x))
#define __get_PRIMASK() 0U
typedef struct { int Instance, gState, RxState; } UART_HandleTypeDef;
typedef struct { int Instance; } FDCAN_HandleTypeDef;
typedef struct { uint32_t Identifier, DataLength; } FDCAN_RxHeaderTypeDef;
UART_HandleTypeDef huart1 = {1,0,0};
FDCAN_HandleTypeDef hfdcan1 = {1};
FDCAN_RxHeaderTypeDef fdcan_rx_header1;
uint8_t fdcan1_rdata[64];
struct { union { struct { int16_t mode,position,velocity,torque; uint16_t id; } motor; uint8_t data[10]; }; } motor_state;
volatile int16_t motor_positions[ARM_MAX_MOTORS], motor_torques[ARM_MAX_MOTORS];
volatile uint32_t motor_feedback_mask, fdcan_tx_errors;
volatile uint8_t motor_read_flag;
volatile uint32_t fdcan_rx_rejected;
uint32_t tick_100ms, tick_1000ms, tick;
uint8_t rx_byte, count = 1, motor_count = 9;
uint8_t frame_buffer[FRAME_MAX_LEN];
uint16_t frame_index, expected_length, data[ARM_MAX_MOTORS];
int16_t pos_[ARM_MAX_MOTORS], tor_[ARM_MAX_MOTORS];
enum { WAIT_HEADER, WAIT_DATA } rx_state;
static int sends, uart_sends, rx_rearms;
static uint32_t last_id, can_ids[128];
static uint8_t last_payload[64];
static uint16_t last_len;
static char uart_output[768];
static int fail_can;
uint32_t HAL_GetTick(void) {return tick;}
int HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *b, int n) {rx_rearms++;return 0;}
int HAL_UART_Transmit_IT(UART_HandleTypeDef *h, uint8_t *b, uint16_t n) {
 assert(n<sizeof(uart_output)); memcpy(uart_output,b,n); uart_output[n]=0; uart_sends++; h->gState=1; return 0;
}
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *h) { return 32; }
static int fifo_pending;
static uint8_t fifo_payload[64];
static uint32_t fifo_id, fifo_len;
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *h, int fifo) { return fifo_pending; }
int HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h,int fifo,FDCAN_RxHeaderTypeDef *hdr,uint8_t *buf) {
 fifo_pending=0; hdr->Identifier=fifo_id; hdr->DataLength=fifo_len; memcpy(buf,fifo_payload,64);return 0;
}
uint16_t get_fdcan_data_size(uint32_t dlc) {return dlc;}
void fdcan_send(FDCAN_HandleTypeDef *h,uint32_t id,uint8_t *buf,uint16_t n) {
 if(fail_can) fdcan_tx_errors++;
 assert(sends<128); can_ids[sends++]=id; last_id=id;last_len=n;memcpy(last_payload,buf,n);
}
uint8_t RX_CheckSum(uint8_t*,uint8_t);
uint16_t GetFrameLengthByHeader(uint8_t);
void ProcessFrame(uint8_t*);
'''
config = main[main.index('#define UART_RX_RING_SIZE'):main.index('/* USER CODE BEGIN PFP */')]
funcs = '\n'.join(function(lib,n) for n in builders+['set_positions_count'])
funcs += '\n'+function(lib,'HAL_FDCAN_RxFifo0Callback')
for n in ['apply_control','GetFrameLengthByHeader','RX_CheckSum','ProcessFrame','HAL_UART_RxCpltCallback','HAL_UART_ErrorCallback','service_uart_rx','service_feedback']:
    funcs += '\n'+function(main,n)
tests = r'''
static void feed(const uint8_t *bytes,int n) {for(int i=0;i<n;i++){rx_byte=bytes[i];HAL_UART_RxCpltCallback(&huart1);}}
static void reply(int id,int pos,int torque) {
 fifo_id=id<<8;fifo_len=12;memset(fifo_payload,0,64);
 fifo_payload[0]=0x24;fifo_payload[1]=4;
 int16_t v[4]={10,pos,0,torque};memcpy(fifo_payload+3,v,8);fifo_pending=1;
 HAL_FDCAN_RxFifo0Callback(&hfdcan1,0);
}
static void checksum(uint8_t *f,int n) { uint8_t sum=0;for(int i=0;i<n-1;i++)sum+=f[i];f[n-1]=(uint8_t)~sum; }
static void control(int action,int n,int seq) {
 uint8_t f[6]={5,action,n,seq>>8,seq,0};checksum(f,6);feed(f,6);service_uart_rx();
}
static int position(uint8_t *f,int n) {
 f[0]=1; for(int i=0;i<n;i++){int value=3000+i;f[2*i+1]=value>>8;f[2*i+2]=value;}
 checksum(f,2*n+2);return 2*n+2;
}
int main(void) {
 uint8_t command[64];int n=position(command,9);
 feed(command,n);service_uart_rx();assert(sends==0); // boot lock
 control(0,9,1);assert(motor_count==9 && control_state==3 && control_result==0 && control_sequence==1);
 control(3,9,2);assert(control_state==0 && sends==0); // unlock never sends a target
 feed(command,7);service_uart_rx();assert(sends==0);
 feed(command+7,13);assert(sends==0);service_uart_rx();assert(sends==1 && last_id==0x8080);
 for(int i=0;i<9;i++){int16_t v;memcpy(&v,last_payload+2*i,2);assert(v==3000+i);}
 for(int i=0;i<10;i++)feed(command,20);
 for(int i=0;i<10;i++)service_uart_rx();assert(sends==11);
 command[19]^=1;feed(command,20);service_uart_rx();assert(sends==11 && uart_bad_frames==1);command[19]^=1;
 feed(command,5);service_uart_rx();tick=30;service_uart_rx();assert(rx_state==WAIT_HEADER);
 feed(command,20);service_uart_rx();assert(sends==12);
 control(0,4,3);assert(control_result==2 && motor_count==9); // must lock first
 uint8_t stop[2]={255,255};feed(stop,2);feed(command,20);service_uart_rx();assert(sends==21 && uart_rx_head==uart_rx_tail);
 assert(control_state==2 && last_len==3 && last_payload[2]==0);
 for(int i=0;i<9;i++)assert(can_ids[12+i]==(0x8001U+i));
 feed(command,20);service_uart_rx();assert(sends==21); // persistent latch
 for(int i=0;i<30;i++)feed(command,20);assert(uart_rx_overflows>0);service_uart_rx();assert(sends==21);
 huart1.RxState=0;HAL_UART_ErrorCallback(&huart1);service_uart_rx();assert(uart_rx_errors==1);
 control(1,9,4);assert(sends==30 && control_state==1 && last_len==3 && last_payload[2]==15);
 uint8_t bad[6]={5,0,4,0,5,0};checksum(bad,6);bad[5]^=1;feed(bad,6);service_uart_rx();assert(motor_count==9);
 control(0,0,5);assert(control_result==1 && motor_count==9);
 control(0,32,6);assert(control_result==1 && motor_count==9);
 // Dynamic counts reuse existing addressed position frames; 9 keeps its broadcast.
 for(int k=0;k<3;k++) {
  int motors=(int[]){1,4,31}[k];sends=0;
  control(0,motors,10+k);assert(control_result==0 && motor_count==motors && control_state==3);
  control(3,motors==1?2:1,20+k);assert(control_result==1 && control_state==3);
  control(3,motors,30+k);assert(control_state==0 && sends==0);
  n=position(command,motors);assert(GetFrameLengthByHeader(1)==n);
  feed(command,n);service_uart_rx();assert(sends==motors && last_id==0x8000U+motors);
  assert(last_len==7 && last_payload[0]==1 && last_payload[2]==10 && last_payload[3]==5 && last_payload[4]==0x20);
  assert((last_payload[5]|last_payload[6]<<8)==3000+motors-1);
  fail_can=1;control(1,motors,40+k);fail_can=0;assert(control_result==3 && control_state==1);
 }
 sends=0;control(0,9,100);motor_feedback_mask=0;
 reply(3,4003,-123);assert(motor_feedback_mask==4 && motor_positions[2]==4003 && motor_torques[2]==-123);
 fifo_id=0x500;fifo_len=8;fifo_pending=1;HAL_FDCAN_RxFifo0Callback(&hfdcan1,0);assert(fdcan_rx_rejected==1 && motor_feedback_mask==4);
 tick=40;service_feedback();assert(uart_sends==1 && strstr(uart_output,"Control:[1,9,3,100,0]") && !strstr(uart_output,"Position:"));
 huart1.gState=0;
 for(int i=1;i<=9;i++)reply(i,4000+i,-i);
 service_feedback();assert(uart_sends==2 && motor_feedback_mask==0);
 assert(strstr(uart_output,"Position:[4001, 4002") && strstr(uart_output,"Torque:[-1, -2"));
 char saved[768];strcpy(saved,uart_output);
 for(int i=1;i<=9;i++)reply(i,5000+i,-i);
 tick=60;service_feedback();assert(uart_sends==2 && strcmp(saved,uart_output)==0);
 huart1.gState=0;service_feedback();assert(uart_sends==3 && strstr(uart_output,"Position:[5001"));
 // Maximum count, signed extrema, complete mask and bounded telemetry buffer.
 control(0,31,101);for(int i=1;i<=31;i++)reply(i,-32768,32767);
 assert(motor_feedback_mask==0x7fffffffUL);tick=150;huart1.gState=0;service_feedback();
 assert(uart_sends==4 && strlen(uart_output)<768 && strstr(uart_output,"Control:[1,31,3,101,0]"));
 assert(motor_feedback_mask==0);
 puts("PASS: dynamic 1/4/9/31 motors, locked configuration, ACK fields, invalid count/checksum, stop latch, unlock without motion, CAN error status, framing/bursts, feedback completeness/sign/size/buffer lifetime");
 return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='arm_control_test_') as d:
    c=Path(d)/'test.c';exe=Path(d)/'test.exe';c.write_text(pre+config+funcs+tests,encoding='latin1')
    subprocess.run(['gcc','-std=c99','-O2',str(c),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
